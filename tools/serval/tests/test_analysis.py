import math
import unittest
from lib.analysis import aligned_errors, response_summary, step_response
from lib.latency import estimate_follow_delay


def frame(t,direction,yaw,mode=1):
    return dict(t=t,direction=direction,values=dict(yaw=yaw,pitch=yaw,mode=mode))


def motion_frames(yaw_lag=.12, pitch_lag=.08, wrap=False):
    def wave(t):
        return .35 * math.sin(4 * t) + .12 * math.sin(9 * t) + .06 * math.sin(17 * t)
    frames = []
    for i in range(651):
        t = i * .01
        yaw = 3.1 + wave(t) if wrap else wave(t)
        actual = 3.1 + wave(t + .001 - yaw_lag) if wrap else .9 * wave(t + .001 - yaw_lag) + .03
        if wrap:
            yaw, actual = math.remainder(yaw, 2 * math.pi), math.remainder(actual, 2 * math.pi)
        frames.extend([
            dict(t=t, direction='tx', values=dict(mode=1, yaw=yaw, pitch=wave(t))),
            dict(t=t + .001, direction='rx', values=dict(mode=1, yaw=actual, pitch=wave(t + .001 - pitch_lag))),
        ])
    return sorted(frames, key=lambda f: f['t'])


class AnalysisTests(unittest.TestCase):
    def test_error_never_uses_future_commands(self):
        data=[frame(0,'tx',1),frame(.01,'rx',.9),frame(.011,'tx',5)]
        error=aligned_errors(data,0,1)[0]
        self.assertAlmostEqual(error['yaw'],.1)
        self.assertEqual(error['tx_t'],0)

    def test_wrap_idle_and_stale_command(self):
        data=[frame(0,'tx',math.radians(179)),frame(.01,'rx',math.radians(-179)),
              frame(.02,'tx',0,0),frame(.021,'rx',.3),frame(.2,'rx',.3)]
        result=aligned_errors(data,0,1)
        self.assertEqual(len(result),1)
        self.assertAlmostEqual(result[0]['yaw'],math.radians(-2))

    def test_known_rmse_and_interval_statistics(self):
        data=[frame(0,'tx',0),frame(.01,'rx',1),frame(.02,'tx',0),frame(.03,'rx',2)]
        result=response_summary(data,0,1)
        self.assertAlmostEqual(result['yaw']['rmse'],math.sqrt(2.5))
        self.assertAlmostEqual(result['yaw']['bias'],-1.5)
        self.assertEqual(result['yaw']['max_abs'],2)
        self.assertAlmostEqual(result['sampling']['tx']['median_ms'],20)
        self.assertEqual(result['samples'],2)

    def test_step_measures_overshoot_and_refuses_moving_setpoint(self):
        data=[]
        for i in range(201):
            t=i*.01
            command=0 if t<.5 else 1
            actual=0 if t<.5 else (min(1.2,(t-.5)*4) if t<.8 else max(1.,1.2-(t-.8)))
            data.extend([frame(t,'tx',command),frame(t,'rx',actual)])
        result=step_response(data,0,2,'pitch')
        self.assertEqual(result['status'],'ok')
        self.assertAlmostEqual(result['overshoot_percent'],20)
        self.assertIsNotNone(result['rise_ms'])
        self.assertIsNotNone(result['settling_ms'])
        for f in data:
            if f['direction']=='tx' and f['t']>.5:
                f['values']['pitch']+=f['t']*.2
        self.assertEqual(step_response(data,0,2,'pitch')['status'],'unavailable')


class FollowDelayTests(unittest.TestCase):
    def test_recovers_known_lag_with_independent_sampling_gain_and_offset(self):
        result = estimate_follow_delay(motion_frames(), 6.51)
        self.assertEqual(result['yaw']['delay_ms'], 120)
        self.assertEqual(result['pitch']['delay_ms'], 80)
        self.assertGreater(result['yaw']['correlation'], .999)

    def test_yaw_wrapping_does_not_create_false_lag(self):
        result = estimate_follow_delay(motion_frames(wrap=True), 6.51)
        self.assertEqual(result['yaw']['delay_ms'], 120)

    def test_no_control_stale_and_stationary_are_not_reported_as_zero_delay(self):
        frames = motion_frames()
        self.assertEqual(estimate_follow_delay(frames, 9)['yaw']['status'], 'stale')
        frames[-2]['values']['mode'] = 0
        self.assertEqual(estimate_follow_delay(frames, 6.51)['yaw']['status'], 'not_controlled')
        frames = motion_frames()
        for f in frames:
            f['values']['yaw'] = .1
        self.assertEqual(estimate_follow_delay(frames, 6.51)['yaw']['status'], 'no_motion')


if __name__=='__main__':
    unittest.main()
