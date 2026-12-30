"""Offline regression. No nodes, network peers or actuator interfaces."""
import math
import unittest
from unittest.mock import MagicMock, patch

from line import model, Leg, Line, arguments
from operator_probe import Operator
from align_start import Approach, Handover, offset, START_DEG, POS, VEL

# Recorded quiet pose for deterministic offline testing only, ROS chain order.
Q = list(map(math.radians, [-90.40165, -138.80521, 39.65574, 16.64077, -.06077, -13.64588,
                            -.01525, 90.40211, -138.80483, -39.66344, 27.75913, .14845,
                            -12.26039, .10484]))


class TestLine(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()
        cls.pre = Leg(cls.m, Q, -12, 2)
        cls.fwd = Leg(cls.m, cls.pre.end, 100, 2)

    def test_pose(self):
        pose = self.m.pose(Q, True)
        for v, expected in zip(pose, [345.47, -241.27, 240.95]):
            self.assertAlmostEqual(v, expected, delta=.01)
        self.assertAlmostEqual(self.pre.margin, 2.701, delta=.01)
        self.assertLess(self.fwd.peak, .42)
        self.assertLess(self.fwd.acc, 1.)

    def test_closed_loop(self):
        q = Q.copy()
        for leg, reverse, dx in [(self.pre, False, -12), (self.fwd, False, 100),
                                 (self.fwd, True, -100)]:
            start = self.m.pose(q, True)
            for n in range(round(leg.duration*100)+100):
                u, _, _, x, y, z, off, angle, drift, error = leg.command(
                    q, min(n*.01, leg.duration), reverse)
                self.assertEqual(u[:7], [0.]*7)
                self.assertLess(max(map(abs, u)), math.radians(.5))
                self.assertLess(max(off, angle, drift, error), .05)
                q = [v+.01*w for v, w in zip(q, u)]
            self.assertAlmostEqual(x, start[0]+dx, delta=.01)
        for v, w in zip(q, self.pre.end):
            self.assertAlmostEqual(v, w, delta=1e-5)

    def test_bounds(self):
        for d, v in [(-30, 2), (101, 2), (0, 1), (10, float('nan')), (10, 0), (100, 4)]:
            with self.assertRaises(RuntimeError):
                Leg(self.m, Q, d, v)
        near = Q.copy()
        near[8] = math.radians(-141.)
        with self.assertRaisesRegex(RuntimeError, 'too close'):
            Leg(self.m, near, -12, 2)

    def test_disturbances(self):
        for i, delta in [(7, .25), (6, .09), (8, float('nan'))]:
            q = Q.copy()
            q[i] += math.radians(delta)
            with self.assertRaises(RuntimeError):
                self.pre.command(q, 0, False)
        with self.assertRaises(RuntimeError):
            self.pre.command(Q, 0, True)

    def test_freshness(self):
        op = object.__new__(Line)
        op.tq = op.ts = 0
        with self.assertRaisesRegex(RuntimeError, '中断'):
            Operator.check(op)
        op.origin, op.q = Q, list(map(math.degrees, Q))
        op.q[9] += .03
        with self.assertRaisesRegex(RuntimeError, '起点变化'):
            op.at_start()

    def test_no_duplicate_feedback(self):
        op = object.__new__(Line)
        op.stamp = 1
        op.executor = MagicMock()
        op.state = 'RUNNING'
        op.check = MagicMock()
        op.publish = MagicMock()
        with self.assertRaisesRegex(RuntimeError, '反馈'):
            op.track(self.pre, 'back', False)
        op.publish.assert_not_called()

    def test_repeat10_is_isolated(self):
        self.assertEqual(arguments([]).speed_mm_s, 2.)
        self.assertEqual(arguments([]).back_mm, 0.)
        self.assertEqual(Operator.expected_limit, 1.)
        args = arguments(['--repeat-10'])
        self.assertEqual((args.speed_mm_s, args.back_mm, args.distance_mm), (10., 0., 100.))
        for bad in [['--speed-mm-s', '10'], ['--repeat-10', '--back-mm', '1']]:
            with self.assertRaises(SystemExit):
                arguments(bad)
        for dx, speed, repeat in [(100, 10, False), (-12, 10, True), (99, 10, True),
                                  (100, 11, True), (100, 2, True)]:
            with self.assertRaises(RuntimeError):
                Leg(self.m, self.pre.end, dx, speed, repeat)

    def test_alignment_bounds_by_joint_name(self):
        nominal = Q[:7] + list(map(math.radians, START_DEG))
        for j, bound in enumerate([5., 5., 5., 5., 10., 10., 10.]):
            for sign in (-1, 1):
                q = nominal[:]
                q[j+7] += math.radians(sign*bound)
                self.assertAlmostEqual(offset(q)[j], -sign*bound)
                q[j+7] += math.radians(sign*.001)
                with self.assertRaisesRegex(RuntimeError, '超出'):
                    offset(q)
        with self.assertRaises(RuntimeError):
            offset([float('nan')]*14)

    def test_alignment_limits_still_checked(self):
        q = Q[:7] + list(map(math.radians, START_DEG))
        q[8] -= math.radians(1.)
        offset(q)
        with self.assertRaisesRegex(RuntimeError, 'joint limit'):
            Approach(self.m, q)

    def test_approach_holds_left_and_lands_at_design(self):
        q = Q[:7] + list(map(math.radians, START_DEG))
        q[-2] -= math.radians(.89148)
        plan = Approach(self.m, q)
        self.assertEqual(plan.at(0.), q)
        self.assertAlmostEqual(plan.goal[0], 333.47382, delta=.001)
        previous = q
        for n in range(201):
            point = plan.at(n*.01)
            self.assertEqual(point[:7], q[:7])
            self.assertLessEqual(max(abs(math.degrees(a-b)) for a,b in zip(previous,point)), .01)
            previous = point
        plan.verify(previous, plan.end, settled=True)
        self.assertLess(max(abs(x-y) for x,y in zip(previous,plan.end)), 1e-9)
        with self.assertRaisesRegex(RuntimeError, '跟踪偏差'):
            plan.verify(q, plan.end, settled=True)

    def test_failed_approach_cannot_activate_velocity(self):
        op, plan = MagicMock(), MagicMock()
        h = Handover(op, plan)
        h.switch = MagicMock()
        h.unique = MagicMock()
        h.controllers = MagicMock(side_effect=[{}, {POS: MagicMock(claimed_interfaces=[])}])
        with self.assertRaisesRegex(RuntimeError, '位置接口'):
            h.execute()
        self.assertEqual([c.kwargs for c in h.switch.call_args_list],
                         [dict(stop=VEL), dict(start=POS), dict(stop=POS)])
        op.begin.assert_not_called()

    def test_new_session_uses_live_wrist_pose(self):
        # Previously rejected after power cycling, including a 0.89 deg J5 shift.
        q = list(map(math.radians, [-90.4026, -138.8055, 39.6613, 16.3328, -.0598,
                                    -13.7056, -.015, 88.3121, -140.7843, -41.3279,
                                    29.196, .3337, -12.2416, -.3154]))
        leg = Leg(self.m, q, 100., 10., True)
        start = self.m.pose(q, True)
        end = self.m.pose(leg.end, True)
        self.assertAlmostEqual(start[0], 332.974, delta=.01)
        self.assertAlmostEqual(end[0]-start[0], 100., delta=.001)
        for x, y in zip(start[1:], end[1:]):
            self.assertAlmostEqual(x, y, delta=.001)
        self.assertLess(max(map(abs, leg.command(q, 0., False)[0])), 1e-8)

    def test_repeat10_closed_loop(self):
        q = self.pre.end
        leg = Leg(self.m, q, 100., 10., True)
        self.assertEqual(leg.duration, 11.)
        self.assertLess(leg.acc, 5.)
        self.assertAlmostEqual(leg.peak, 2.036, delta=.01)
        x0 = self.m.pose(q, True)[0]
        for rev in [False, True]:
            for n in range(1201):
                u, _, v, x, *rest = leg.command(q, min(n*.01, 11.), rev)
                self.assertEqual(u[:7], [0.]*7)
                self.assertLess(max(map(abs, u)), math.radians(2.2))
                self.assertLess(rest[-1], .1)
                if n == 550:
                    self.assertAlmostEqual(v, -10 if rev else 10)
                q = [x+.01*y for x, y in zip(q, u)]
            self.assertAlmostEqual(x, x0 if rev else x0+100., delta=.01)

    def test_released_quiet_gate(self):
        for case in ('quiet','drift','never','stale','gap'):
            op = MagicMock()
            op.startup_range_deg = Operator.startup_range_deg
            self.assertEqual(op.startup_range_deg, .1)
            op.q,op.state,op.stamp = [0.]*14,'INACTIVE',0
            h = Handover(op,MagicMock())
            def spin(*args,**kwargs):
                op.stamp += 10_000_000
                if case=='drift' and op.stamp >= 400_000_000:
                    op.q[13] = .1
                if case=='never':
                    op.q[0] = .1 * ((op.stamp//200_000_000)%2)
                if case=='gap' and op.stamp == 500_000_000:
                    op.stamp += 20_000_000
            op.spin.side_effect = spin
            with patch('align_start.clock',side_effect=lambda: op.stamp*1e-9), \
                 patch('align_start.time.time_ns',side_effect=lambda: op.stamp+(21_000_000 if case=='stale' else 0)):
                if case in ('never','stale'):
                    with self.assertRaises(RuntimeError):
                        h.wait_released()
                else:
                    h.wait_released()
                    self.assertGreaterEqual(op.stamp,{'quiet':1.01,'drift':1.41,'gap':1.52}[case]*1e9)
            op.publish.assert_not_called()
            h.switcher.call_async.assert_not_called()

    def test_repeat30_isolated(self):
        args = arguments(['--repeat-30'])
        self.assertEqual((args.speed_mm_s, args.back_mm, args.distance_mm), (30., 0., 100.))
        for bad in [['--speed-mm-s', '30'], ['--repeat-30','--repeat-10'],
                    ['--repeat-30', '--distance-mm', '100']]:
            with self.assertRaises(SystemExit):
                arguments(bad)
        for params in [(100,30,True,False),(100,30,False,False),(100,30,True,True),
                       (99,30,False,True),(100,10,False,True)]:
            with self.assertRaises(RuntimeError):
                Leg(self.m,self.pre.end,*params)

    def test_repeat30_path(self):
        q = Q[:7] + list(map(math.radians, START_DEG))
        leg = Leg(self.m, q, 100., 30., repeat30=True)
        self.assertLess(leg.acc, 5.)
        self.assertLess(leg.peak, 8.)
        self.assertGreater(leg.margin, 2.25)
        self.assertAlmostEqual(leg.duration, 100/30+2.2)
        x0 = self.m.pose(q, True)[0]
        for rev in (False,True):
            flat = 0
            for n in range(660):
                u, _, v, x, *rest = leg.command(q, min(n*.01,leg.duration), rev)
                self.assertEqual(u[:7],[0.]*7)
                self.assertLess(max(map(abs,u)), math.radians(6.))
                self.assertLess(rest[-1], .2)
                flat += abs(v - (-30 if rev else 30)) < 1e-6
                q = [a+.01*b for a,b in zip(q,u)]
            self.assertGreater(flat, 110)
            self.assertAlmostEqual(x,x0 if rev else x0+100.,delta=.01)

    def test_adjustable(self):
        leg = Leg(self.m, Q, 3.2, 1.75)
        self.assertAlmostEqual(self.m.pose(leg.end, True)[0]-self.m.pose(Q, True)[0],
                               3.2, delta=.001)
        self.assertLess(max(map(abs, leg.command(leg.end, leg.duration, False)[0])), 1e-6)


if __name__ == '__main__':
    unittest.main()
