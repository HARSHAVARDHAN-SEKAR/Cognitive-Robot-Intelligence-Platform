import math
from crip_safety.predictive_guard import PredictiveGuard, closest_approach, applied_scale


def sample(actor_x=1.5, actor_v=-.8, robot_x=0.0):
    g = PredictiveGuard()
    for i in range(6):
        t = i*100_000_000
        g.observe('robot',t,(robot_x,0.0,0.0))
        g.observe('actor',t,(actor_x+actor_v*(i-5)*.1,0.0))
    return g


def test_head_on():
    d,t=closest_approach(1.5,0,-1.06,0)
    assert math.isclose(d,.44) and t==1
    assert sample().evaluate(500_000_000,.26)['scale']==0


def test_clear_and_slow():
    assert sample(3).evaluate(500_000_000,.26)['scale']==1
    s=sample(1.8,0).evaluate(500_000_000,.26)['scale']
    assert s==1
    s=sample(1.2,0).evaluate(500_000_000,.26)['scale']
    assert 0<s<1


def test_stale_and_reset():
    g=sample()
    assert g.evaluate(900_000_000,.1)['reason']=='stale_or_future_pose'
    assert g.evaluate(0,.1)['reason']=='clock_reset'
    assert g.evaluate(0,.1)['scale']==0


def test_missing_or_unpaired():
    g=PredictiveGuard()
    g.observe('robot',0,(0,0,0))
    g.observe('actor',1,(1,0))
    assert g.evaluate(1,.1)['scale']==0


def test_modes_and_bounds():
    assert applied_scale('off',0)==1
    assert applied_scale('shadow',0)==1
    assert applied_scale('active',0)==0
    assert applied_scale('active',2)==1
    assert applied_scale('active',float('nan'))==0
    assert applied_scale('invalid',1)==0
