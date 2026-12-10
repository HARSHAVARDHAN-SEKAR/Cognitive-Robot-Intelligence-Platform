#!/usr/bin/env python3
"""
crip_llm_brain.llm_brain_node

The CRIP LLM Brain (Milestone 3).

Pipeline:
    natural-language mission
        -> planner backend (anthropic | ollama | mock)  [planner.py]
        -> grounding against the M2 world model
        -> ordered task execution
        -> goals handed to the safety-supervised controller

Navigation labels are grounded through the world model. Missing or unknown
navigation targets are rejected. Search/exploration is not implemented here.
Report tasks request a scene assessment from the configured VLM backend.

Interfaces:
    service  ~/plan_mission   (crip_interfaces/PlanMission)  -- plan + execute
    publish  /brain/explanation (std_msgs/String)            -- shared with M1 brain
    publish  /brain/goal_pose (geometry_msgs/PoseStamped)    -- visualization only
    action   navigate_to_pose (nav2_msgs/NavigateToPose)     -- M5 closed-loop drive

Navigation (M5): navigate_to tasks are sent to Nav2's NavigateToPose action
and the executor waits for the real result. Without an available action server,
navigation fails rather than reporting unverified success.
"""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String, Bool
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from crip_interfaces.srv import (PlanMission, HaveISeen, QueryEntities,
                                 AnalyzeScene, RecordExperience,
                                 RecallExperience)
from crip_interfaces.msg import Task

from crip_llm_brain.planner import make_planner, PlannerError

try:
    from nav2_msgs.action import NavigateToPose
    _HAVE_NAV2 = True
except ImportError:  # nav2_msgs not present in minimal installs
    NavigateToPose = None
    _HAVE_NAV2 = False


class LLMBrainNode(Node):
    def __init__(self):
        super().__init__('llm_brain')
        self.planner = make_planner(self.get_logger())

        # DEADLOCK FIX: plan_mission calls other services from INSIDE its own
        # service callback. With the default single-threaded executor the
        # executor is blocked in our callback, so client responses can never
        # be processed -> every wait times out -> planner sees zero known
        # labels -> always falls back to "search_for". A reentrant callback
        # group + MultiThreadedExecutor lets responses run in parallel.
        self.cbg = ReentrantCallbackGroup()

        # clients onto the world model (M2)
        self.cli_seen = self.create_client(
            HaveISeen, '/world_model/have_i_seen', callback_group=self.cbg)
        self.cli_query = self.create_client(
            QueryEntities, '/world_model/query_entities', callback_group=self.cbg)
        self.cli_vlm = self.create_client(
            AnalyzeScene, '/vlm/analyze_scene', callback_group=self.cbg)
        self.cli_record = self.create_client(
            RecordExperience, '/memory/record_experience', callback_group=self.cbg)
        self.cli_recall = self.create_client(
            RecallExperience, '/memory/recall_experience', callback_group=self.cbg)

        # Nav2 action client is the sole navigation dispatch path.
        self._nav_client = (ActionClient(self, NavigateToPose, 'navigate_to_pose')
                            if _HAVE_NAV2 else None)
        self.declare_parameter('nav_timeout', 120.0)

        self._exec_lock = threading.Lock()
        self._safety_lock = threading.Lock()
        self._estop_state = None
        self._mission_abort = threading.Event()
        self._nav_uncertain = threading.Event()
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/safety/estop_state',
                                 self._on_estop_state, state_qos)

        self.plan_srv = self.create_service(
            PlanMission, '~/plan_mission', self.handle_plan_mission,
            callback_group=self.cbg)

        self.exp_pub = self.create_publisher(String, 'brain/explanation', 10)
        self.goal_pub = self.create_publisher(
            PoseStamped, 'brain/goal_pose', 10)

        self.get_logger().info('llm_brain node ready')

    def _on_estop_state(self, msg):
        with self._safety_lock:
            self._estop_state = bool(msg.data)
            if msg.data:
                self._mission_abort.set()

    def _wait_navigation(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            if self._mission_abort.wait(0.02):
                break
        return future.done()

    # ---- world-model helpers ----
    def _known_labels(self, timeout=2.0):
        """Best-effort list of labels currently in the world model."""
        if not self.cli_query.wait_for_service(timeout_sec=timeout):
            return []
        req = QueryEntities.Request()
        fut = self.cli_query.call_async(req)
        if not self._wait(fut, timeout):
            return []
        res = fut.result()
        return sorted({e.label for e in res.entities}) if res else []

    def _resolve(self, label, timeout=2.0):
        """Return a Point for a label, or None if the robot hasn't seen it."""
        if not label:
            return None
        if not self.cli_seen.wait_for_service(timeout_sec=timeout):
            return None
        req = HaveISeen.Request(label=label)
        fut = self.cli_seen.call_async(req)
        if not self._wait(fut, timeout):
            return None
        res = fut.result()
        if res and res.seen:
            return res.closest.position
        return None

    def _wait(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.done()

    def _explain(self, text):
        self.exp_pub.publish(String(data=text))
        self.get_logger().info(text)

    # ---- main service ----
    def _reject(self, resp, reason):
        resp.accepted = False
        resp.rejection_reason = reason
        self._explain(reason)
        return resp

    def handle_plan_mission(self, req, resp):
        mission = req.mission.strip()
        if not mission:
            return self._reject(resp, "empty mission")
        # Reserve the executor before planning so two concurrent requests
        # cannot both receive an accepted response.
        if not self._exec_lock.acquire(blocking=False):
            return self._reject(resp, "busy executing or planning a mission")

        worker_started = False
        try:
            with self._safety_lock:
                if self._estop_state is not False:
                    return self._reject(resp, "E-stop engaged or state unavailable")
                if self._nav_uncertain.is_set():
                    return self._reject(resp, "previous Nav2 goal state uncertain; verify and restart")
                self._mission_abort.clear()
            self._explain(f"received mission: {mission!r}")
            # Memory is advisory; its failure must not block planning.
            try:
                self._recall_similar(mission)
            except Exception as exc:
                self.get_logger().warning(f"memory recall failed: {exc}")

            known = self._known_labels()
            plan = self.planner.plan(mission, known)
            if not plan.tasks:
                return self._reject(resp, "plan contains no tasks")

            grounded_tasks = []
            for t in plan.tasks:
                if t.action not in ("navigate_to", "wait", "report"):
                    return self._reject(resp, f"unsupported task: {t.action}")
                duration = float(t.duration)
                if not math.isfinite(duration) or duration < 0.0:
                    return self._reject(resp, "invalid task duration")
                msg = Task(action=t.action, target_label=t.target_label,
                           duration=duration, note=t.note)
                if t.action == "navigate_to":
                    pt = self._resolve(t.target_label)
                    if pt is None:
                        return self._reject(
                            resp, f"cannot ground '{t.target_label}': not in "
                            f"world model. Known: {known or '(none)'}")
                    if not all(math.isfinite(v) for v in (pt.x, pt.y, pt.z)):
                        return self._reject(resp, "invalid navigation coordinates")
                    msg.target_point = Point(x=pt.x, y=pt.y, z=pt.z)
                elif t.action == "wait" and duration > 30.0:
                    return self._reject(resp, "wait duration exceeds 30 seconds")
                grounded_tasks.append(msg)

            if self._mission_abort.is_set():
                return self._reject(resp, "mission interrupted by E-stop during planning")
            resp.accepted = True
            resp.tasks = grounded_tasks
            resp.summary = plan.summary
            self._explain(f"plan accepted ({len(grounded_tasks)} tasks): {plan.summary}")
            # The worker owns the lock once started. Acceptance is not success.
            threading.Thread(target=self._execute,
                             args=(grounded_tasks, mission), daemon=True).start()
            worker_started = True
            return resp
        except PlannerError as exc:
            return self._reject(resp, f"planning failed: {exc}")
        except Exception as exc:
            return self._reject(resp, f"mission preparation failed: {exc}")
        finally:
            if not worker_started:
                self._exec_lock.release()

    def _vlm_report(self, subject, timeout=10.0):
        """Ask the VLM what it currently sees; fall back gracefully."""
        if not self.cli_vlm.wait_for_service(timeout_sec=2.0):
            return False, "VLM unavailable; no visual report"
        q = f"Describe the {subject}" if subject else ""
        fut = self.cli_vlm.call_async(AnalyzeScene.Request(question=q))
        if not self._wait(fut, timeout):
            return False, "VLM did not respond in time"
        res = fut.result()
        if not res or not res.ok:
            return False, f"VLM error: {res.error if res else 'no response'}"
        a = res.assessment
        return True, (f"{a.caption} (risk={a.risk_level}; {a.recommendation})"
                if a.recommendation else a.caption)

    # ---- memory (M8) ----
    def _recall_similar(self, mission, k=3, timeout=3.0):
        if not self.cli_recall.wait_for_service(timeout_sec=1.5):
            return
        fut = self.cli_recall.call_async(
            RecallExperience.Request(query=mission, k=k))
        if not self._wait(fut, timeout):
            return
        res = fut.result()
        if res and res.ok and res.texts:
            top = res.texts[0]
            score = res.scores[0] if res.scores else 0.0
            if score > 0.2:
                self._explain(f"recalled similar past experience "
                              f"(sim={score:.2f}): {top[:80]}")

    def _record_experience(self, mission, outcome, tasks, timeout=3.0):
        if not mission or not self.cli_record.wait_for_service(timeout_sec=1.5):
            return
        actions = ",".join(t.action for t in tasks)
        text = f"mission: {mission} | outcome: {outcome} | tasks: {actions}"
        md = json.dumps({"outcome": outcome, "n_tasks": len(tasks)})
        fut = self.cli_record.call_async(
            RecordExperience.Request(text=text, metadata_json=md))
        self._wait(fut, timeout)

    # ---- navigation (M5) ----
    def _navigate_to(self, point):
        """Return True only after a successful Nav2 action result."""
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position = point
        goal.pose.orientation.w = 1.0
        # Visualization only. Do not publish to Nav2's /goal_pose input.
        self.goal_pub.publish(goal)

        timeout = float(self.get_parameter('nav_timeout').value)
        if self._nav_client is None or not self._nav_client.wait_for_server(
                timeout_sec=3.0):
            self._explain("Nav2 action server unavailable; navigation failed")
            return False

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal
        if self._mission_abort.is_set():
            self._explain("E-stop: navigation dispatch blocked")
            return False
        try:
            send_future = self._nav_client.send_goal_async(nav_goal)
        except Exception:
            self._nav_uncertain.set()
            raise
        if not self._wait_navigation(send_future, 10.0):
            self._nav_uncertain.set()
            # If a goal is accepted after this timeout, request cancellation.
            def cancel_late_goal(future):
                try:
                    late_handle = future.result()
                    if late_handle and late_handle.accepted:
                        late_handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().warning(f"late goal cancellation failed: {exc}")
            send_future.add_done_callback(cancel_late_goal)
            self._explain("Nav2 acceptance interrupted or timed out; cancellation requested if accepted later; new missions blocked")
            return False
        try:
            handle = send_future.result()
        except Exception:
            self._nav_uncertain.set()
            raise
        if not handle or not handle.accepted:
            self._explain("Nav2 rejected the goal")
            return False

        goal_id = bytes(handle.goal_id.uuid).hex()
        self._explain(f"Nav2 goal accepted: {goal_id}")
        # Treat the goal as uncertain until a terminal action result arrives.
        self._nav_uncertain.set()
        result_future = handle.get_result_async()
        done = self._wait_navigation(result_future, timeout)
        interrupted = self._mission_abort.is_set() or not done
        if interrupted and not result_future.done():
            reason = "E-stop" if self._mission_abort.is_set() else "navigation timeout"
            self._explain(f"{reason}: requesting active Nav2 goal cancellation")
            cancel_future = handle.cancel_goal_async()
            if not self._wait(cancel_future, 5.0):
                self._explain("Nav2 cancellation response not received")
            elif not cancel_future.result().goals_canceling:
                self._explain("Nav2 cancellation not confirmed")
            if not self._wait(result_future, 5.0):
                self._explain("Nav2 terminal result not received; new missions blocked")
                return False

        result = result_future.result()
        if result is None:
            self._explain("Nav2 returned no result")
            return False
        status = result.status
        error_code = getattr(result.result, "error_code", 0)
        error_msg = getattr(result.result, "error_msg", "")
        # action_msgs/GoalStatus: 4=SUCCEEDED, 5=CANCELED, 6=ABORTED.
        name = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(status, str(status))
        self._explain(f"Nav2 result: {name} goal_id={goal_id} "
                      f"error_code={error_code} error_msg={error_msg!r}")
        if status in (4, 5, 6):
            self._nav_uncertain.clear()
        return (status == 4 and error_code == 0 and not interrupted
                and not self._mission_abort.is_set())

    # ---- execution ----
    def _execute(self, tasks, mission=""):
        # handle_plan_mission reserved the lock before starting this worker.
        outcome = "failure"
        try:
            for i, t in enumerate(tasks, 1):
                if self._mission_abort.is_set():
                    self._explain("E-stop: aborting remaining mission tasks")
                    break
                if t.action == "navigate_to":
                    self._explain(
                        f"[{i}/{len(tasks)}] navigating to {t.target_label} "
                        f"({t.target_point.x:.2f},{t.target_point.y:.2f})")
                    if not self._navigate_to(t.target_point):
                        self._explain(
                            f"navigation to {t.target_label} did not succeed; "
                            "aborting remaining tasks")
                        break
                elif t.action == "wait":
                    self._explain(f"[{i}/{len(tasks)}] waiting {t.duration:.1f}s")
                    if self._mission_abort.wait(t.duration):
                        break
                elif t.action == "report":
                    ok, desc = self._vlm_report(t.target_label)
                    self._explain(f"[{i}/{len(tasks)}] report: {desc}")
                    if not ok:
                        break
                else:
                    self._explain(f"unsupported task: {t.action}")
                    break
            else:
                if not self._mission_abort.is_set():
                    outcome = "success"
        except Exception as exc:
            self._explain(f"mission execution failed: {exc}")
        finally:
            try:
                self._explain(f"mission finished: {outcome}")
                self._record_experience(mission, outcome, tasks)
            except Exception as exc:
                self.get_logger().warning(f"mission outcome logging failed: {exc}")
            finally:
                self._exec_lock.release()


def main(args=None):
    rclpy.init(args=args)
    node = LLMBrainNode()
    # MultiThreadedExecutor is REQUIRED: see deadlock note in __init__.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
