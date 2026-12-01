"""Incline attachment tests with simulated inputs."""

from functools import lru_cache
from types import SimpleNamespace
import sys
import unittest


def _test_classes(*groups):
    """Expose each group's own TestCase classes to unittest and Catkin nose.

    The fixture scopes keep same-named helpers from different test groups
    independent. Imported fixture classes are registered only at their origin.
    """
    classes = {}
    for group in groups:
        prefix = group.__name__ + ".<locals>."
        for name, case in vars(group()).items():
            if (isinstance(case, type) and issubclass(case, unittest.TestCase)
                    and case.__qualname__ == prefix + name):
                if name in classes:
                    raise ValueError(f"Duplicate test class: {name}")
                classes[name] = case
    return classes


@lru_cache(maxsize=None)
def _incline_approach_parity_cases():
    """Behavior parity and isolation for the independently copied approach path."""
    import math
    import copy
    import unittest
    from unittest import mock
    import rospy
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget, State
    from nav_msgs.msg import Odometry
    from px4_wall_ceiling_control.domain.geometry import quaternion_angle
    from px4_wall_ceiling_control.domain.horizontal_equilibrium import HorizontalEquilibrium
    from px4_wall_ceiling_control.msg import WallPerchStatus as W, AttachmentControlCandidate as C, OperatorCommand as O
    fixture = _incline_integration_cases()
    from test_wall import _attachment_safety_cases
    _shared = _attachment_safety_cases()
    WallDecision = _shared.WallDecision
    OutputMux = _shared.OutputMux
    pose = _incline_attachment_cases().pose


    class InclineApproachParityTests(unittest.TestCase):
        setUp = fixture.InclineBoundaryTests.setUp
        node = fixture.InclineBoundaryTests.node
        feedback = fixture.InclineBoundaryTests.feedback
        def test_copied_control_matches_wall_for_same_feedback(self):
            n = self.node()
            self.feedback(n)
            n.state = W.STATE_SLOW_APPROACH
            n._horizontal_attitude = WallDecision._horizontal_attitude.__get__(n, WallDecision)
            n.horizontal_equilibrium = HorizontalEquilibrium()
            n.horizontal_equilibrium.ready = n.horizontal_equilibrium.frozen = True
            axis = (.04, -.02, math.sqrt(1.-.04**2-.02**2))
            n.horizontal_equilibrium.axis = n.incline_approach_equilibrium.axis = axis
            n.horizontal_takeover_yaw = n.incline_approach_yaw = .7
            n.approach_altitude_m = n.incline_approach_reference = 2.
            n.approach_base_vertical_thrust = n.incline_approach_base = .49
            for height,vz,vxy in [(2.,0.,(0.,0.)),(1.8,-.2,(.3,-.1)),(2.2,.4,(-.1,.2)),(3.,.9,(.7,-.6))]:
                with self.subTest(height=height,vz=vz):
                    self.clock += .02; self.feedback(n)
                    n.odom.pose.pose.position.z = height
                    n.odom.twist.twist.linear.z = vz
                    n.horizontal_measured = vxy
                    f = n._incline_feedback_at(rospy.Time.now())
                    _,q_wall,t_wall,_ = n._candidate(rospy.Time.now())
                    q_incline,t_incline = n._incline_approach_control(rospy.Time.now(),f)
                    self.assertLess(quaternion_angle(q_wall,q_incline),1.e-7)
                    self.assertAlmostEqual(t_wall,t_incline,places=7)

        def test_incline_does_not_call_wall_candidate_or_approach_controller(self):
            n = self.node(); self.feedback(n)
            n._candidate = mock.Mock(side_effect=AssertionError('wall candidate used'))
            n._horizontal_attitude = mock.Mock(side_effect=AssertionError('wall horizontal path used'))
            n._vertical_height_thrust = mock.Mock(side_effect=AssertionError('wall vertical path used'))
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f,pose(0),.49))
            n.state = W.STATE_SLOW_APPROACH
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase,'APPROACH')
            self.assertTrue(n.control_candidate_publisher.publish.call_args[0][0].valid)
            self.assertIsNot(n.incline_approach_controller,n.horizontal_controller)
            self.assertIsNot(n.incline_approach_equilibrium,n.horizontal_equilibrium)
            self.assertEqual(n.horizontal_controller.target,(0.,0.))

        def test_incline_height_and_speed_parameters_are_independent(self):
            n = self.node(); self.feedback(n)
            n.recovery_height_to_speed_kp = 9.
            n.horizontal_approach_speed = .3
            n.approach_altitude_m = 100.
            n.approach_base_vertical_thrust = .1
            n.odom.pose.pose.position.z = 1.9
            f = n._incline_feedback_at(rospy.Time.now())
            _,thrust = n._incline_approach_control(rospy.Time.now(),f)
            self.assertAlmostEqual(n.incline_approach_target_speed,.05)
            self.assertAlmostEqual(thrust,.505)
            self.assertAlmostEqual(n.incline_settings.horizontal_approach_speed_mps,.1)

        def test_takeover_baseline_is_captured_on_edge_and_retained(self):
            n=self.node();self.feedback(n)
            n.incline_approach_reference=n.incline_approach_base=n.incline_approach_takeover=None
            n.incline_approach_last_mode='POSCTL'
            n.odom.pose.pose.position.z=1.9
            state=State(connected=True,armed=True,mode='OFFBOARD');state.header.stamp=rospy.Time.now()
            n._incline_approach_on_state(state)
            self.assertAlmostEqual(n.incline_approach_reference,1.9)
            self.assertAlmostEqual(n.incline_approach_takeover,.49)
            self.clock += .5;self.feedback(n)
            n.incline_approach_source=(AttitudeTarget(thrust=.8),rospy.Time.from_sec(self.clock-1.))
            n.odom.pose.pose.position.z=1.5
            self.assertTrue(n._incline_approach_begin(n._incline_feedback_at(rospy.Time.now())))
            self.assertAlmostEqual(n.incline_approach_reference,1.9)
            self.assertAlmostEqual(n.incline_approach_takeover,.49)

        def test_posctl_wait_is_not_reported_as_control_feedback_failure(self):
            n=self.node();self.feedback(n)
            n.flight_state.mode='POSCTL';n.manager_phase='WAITING_WALL'
            n.horizontal_velocity_reason='水平速度反馈有效'
            n._incline_cycle(rospy.Time.now())
            status=n._incline_status(rospy.Time.now(),n.incline_feedback,False)
            self.assertEqual(n.incline.phase,'WAIT')
            self.assertNotIn('失效',status.reason)
            self.assertEqual(status.horizontal_velocity_reason,'水平速度反馈有效')

        def test_incline_approach_has_far_descent_and_timeout_protection(self):
            for cause in ('far','descent','timeout','angular'):
                with self.subTest(cause=cause):
                    n = self.node(); self.feedback(n)
                    f = n._incline_feedback_at(rospy.Time.now())
                    self.assertTrue(n.incline.start(f,pose(0),.49))
                    n.state = W.STATE_SLOW_APPROACH
                    self.clock += .02; self.feedback(n,front=1.81 if cause=='far' else .4)
                    if cause=='descent': n.odom.twist.twist.linear.z=-.81
                    if cause=='angular': n.odom.twist.twist.angular.x=3.01
                    if cause=='timeout': n.incline.entered=self.clock-n.incline_settings.approach_timeout_s-.02
                    n._incline_cycle(rospy.Time.now())
                    self.assertEqual(n.incline.phase,'LAND')
                    self.assertTrue(n.abort_land_requested)

        def test_unhealthy_range_and_paused_velocity_cannot_trigger_flip(self):
            for cause in ('range','velocity'):
                n=self.node(); self.feedback(n)
                f=n._incline_feedback_at(rospy.Time.now())
                self.assertTrue(n.incline.start(f,pose(0),.49)); n.state=W.STATE_SLOW_APPROACH
                self.clock += .02; self.feedback(n,front=.1)
                if cause=='range': n.sensor_health.front_valid=False
                else: n.horizontal_velocity_ready=False
                n._incline_cycle(rospy.Time.now())
                self.assertEqual(n.incline.phase,'APPROACH')

        def test_approach_final_thrust_matches_wall_without_flip_ramp(self):
            m=OutputMux.__new__(OutputMux);m.max_thrust=.85;m.min_thrust=.1
            from px4_wall_ceiling_control.domain.incline_attachment import InclineSettings
            m.incline_output_settings=InclineSettings(enabled=True,flip_thrust_max=.85)
            m._wall_publication_seed=mock.Mock(return_value=(pose(0),.49,rospy.Time.from_sec(self.clock-.02),C.SOURCE_WALL))
            for demand in (.37,.60):
                target=AttitudeTarget(orientation=Quaternion(*pose(0)),thrust=demand)
                incline=C(incline_active=True,control_phase=W.STATE_SLOW_APPROACH)
                wall=C(incline_active=False,control_phase=W.STATE_SLOW_APPROACH)
                self.assertAlmostEqual(m._limit_wall_publication(rospy.Time.now(),copy.deepcopy(target),incline).thrust,
                                       m._limit_wall_publication(rospy.Time.now(),copy.deepcopy(target),wall).thrust)

        def test_copied_rc_correction_matches_wall_and_keeps_private_history(self):
            m=OutputMux.__new__(OutputMux)
            m.rc_assist_enabled=m.rc_roll_yaw_enabled=True
            m.rc_ceiling_roll_pitch_enabled=False
            m.flight_state=State(connected=True,armed=True,mode='OFFBOARD')
            m.flight_state_at=rospy.Time.now();m.state_timeout_s=1.5;m.rc_at=rospy.Time.now()
            m.rc_roll_rad=m.rc_pitch_rad=m.rc_yaw_rad=0.;m.rc_trim_at=None
            m.rc_free_max_angle_deg=5.;m.rc_yaw_max_deg=15.;m.rc_slew_deg_s=90.;m.rc_yaw_slew_deg_s=20.
            m.rc_preview_publisher=mock.Mock();m.rc_age_publisher=mock.Mock()
            m._rc_ready=mock.Mock(return_value=True)
            m._calibrated_rc_fraction=lambda axis: -.8 if axis=='roll' else .2
            m._wall_control=lambda now,candidate:candidate
            candidate=C(control_phase=W.STATE_SLOW_APPROACH)
            q=Quaternion(*pose(2.))
            wall=m._calibrated_rc_attitude(rospy.Time.now(),q,C.SOURCE_WALL,candidate)
            old=(m.rc_roll_rad,m.rc_yaw_rad)
            incline=m._incline_approach_assisted_attitude(rospy.Time.now(),q)
            self.assertLess(quaternion_angle(tuple(getattr(wall,k) for k in 'xyzw'),
                                            tuple(getattr(incline,k) for k in 'xyzw')),1.e-7)
            self.assertEqual((m.rc_roll_rad,m.rc_yaw_rad),old)
            self.assertNotEqual(m.incline_rc_roll_rad,0.)

        def test_actual_publication_pipeline_uses_private_incline_path(self):
            from px4_wall_ceiling_control.domain.incline_attachment import InclineSettings
            m=OutputMux.__new__(OutputMux)
            now=rospy.Time.now()
            c=C(source=C.SOURCE_WALL,kind=C.KIND_ATTITUDE_THRUST,incline_active=True,
                control_phase=W.STATE_SLOW_APPROACH,valid=True,phase_valid=True,
                maneuver_id='incline-private',control_sequence=1,thrust_normalized=.60,
                attitude_setpoint=Quaternion(*pose(0)))
            c.header.stamp=now
            m.wall_candidate_snapshot=(c,now);m.wall_maneuver_id=c.maneuver_id
            m._wall_fresh=mock.Mock(return_value=True);m._wall_candidate_problem=mock.Mock(return_value='')
            m.wall_candidate_timeout_s=.3;m.state_timeout_s=1.5;m.status_timeout_s=.5
            m.flight_state=State(connected=True,armed=True,mode='OFFBOARD');m.flight_state_at=now
            m.wall_status=None;m.odom=Odometry();m.odom.pose.pose.orientation=Quaternion(*pose(0))
            m.operator=O(mode=O.MODE_INCLINE,enable_control=True)
            m.max_thrust=.85;m.min_thrust=.1
            m.incline_output_settings=InclineSettings(enabled=True,flip_thrust_max=.85)
            m._attitude_target=lambda at,q,t: AttitudeTarget(orientation=q,thrust=t)
            m._assisted_attitude=mock.Mock(side_effect=AssertionError('side-wall output called'))
            m._wall_publication_seed=mock.Mock(return_value=(pose(0),.49,now-rospy.Duration(.02),C.SOURCE_WALL))
            m._publish_recovery_preview=mock.Mock()
            m.attitude_publisher=mock.Mock();m.approach_target_publisher=mock.Mock()
            m.rc_assist_enabled=True;m.rc_at=now
            m._rc_ready=mock.Mock(return_value=True)
            m._calibrated_rc_fraction=lambda axis:-.8 if axis=='roll' else 0.
            m.rc_preview_publisher=mock.Mock();m.rc_age_publisher=mock.Mock()
            m.approach_previous_target=pose(2.)
            self.assertEqual(m._publish_candidate(now,c),m.OUTPUT_ATTITUDE_THRUST)
            sent=m.attitude_publisher.publish.call_args[0][0]
            self.assertAlmostEqual(sent.thrust,.60)
            self.assertNotEqual(sent.orientation.x,0.)
            self.assertEqual(m.approach_previous_target,pose(2.))
            self.assertTrue(hasattr(m,'incline_approach_previous_target'))
            m._assisted_attitude.assert_not_called()

        def test_incline_full_roll_reaches_ten_degrees_after_final_limit(self):
            from px4_wall_ceiling_control.domain.geometry import euler_from_quaternion, rotate_vector
            m=OutputMux.__new__(OutputMux)
            now=rospy.Time.now()
            m.flight_state=State(connected=True,armed=True,mode='OFFBOARD')
            m.flight_state_at=now;m.state_timeout_s=1.5;m.status_timeout_s=.5
            m.wall_status=None;m.rc_assist_enabled=True;m.rc_at=now
            m._rc_ready=mock.Mock(return_value=True)
            m._calibrated_rc_fraction=lambda axis:1. if axis=='roll' else 0.
            m.rc_preview_publisher=mock.Mock();m.rc_age_publisher=mock.Mock()
            m.approach_target_publisher=mock.Mock()
            roll10=(math.sin(math.radians(5.)),0.,0.,math.cos(math.radians(5.)))
            m.incline_rc_roll_rad=math.radians(10.);m.incline_rc_yaw_rad=0.;m.incline_rc_at=now
            m.incline_approach_previous_target=roll10;m.incline_approach_previous_at=now
            candidate=C(control_phase=W.STATE_SLOW_APPROACH)
            assisted=m._incline_approach_assisted_attitude(now,Quaternion(*pose(0)))
            target=AttitudeTarget(orientation=assisted,thrust=.49)
            sent=m._limit_incline_approach_target(now,target,C.SOURCE_WALL,candidate)
            q=tuple(getattr(sent.orientation,k) for k in 'xyzw')
            self.assertAlmostEqual(math.degrees(euler_from_quaternion(q)[0]),10.,places=5)
            self.assertAlmostEqual(m._incline_approach_output_settings()['max_tilt_deg'],10.)
            self.assertAlmostEqual(m._incline_approach_output_settings()['rc_roll_deg'],10.)
            # Combined automatic tilt and RC input must still obey the total cone.
            assisted=m._incline_approach_assisted_attitude(now,Quaternion(*pose(5)))
            target=AttitudeTarget(orientation=assisted,thrust=.49)
            sent=m._limit_incline_approach_target(now,target,C.SOURCE_WALL,candidate)
            q=tuple(getattr(sent.orientation,k) for k in 'xyzw')
            tilt=math.degrees(math.acos(max(-1.,min(1.,rotate_vector(q,(0.,0.,1.))[2]))))
            self.assertLessEqual(tilt,10.+1e-6)

        def test_incline_output_rejects_limits_above_ten_degrees(self):
            for key in ('max_tilt_deg','rc_roll_deg'):
                m=OutputMux.__new__(OutputMux)
                with mock.patch.object(rospy,'get_param',side_effect=lambda name,default:10.1 if name.endswith('/'+key) else default):
                    with self.assertRaises(ValueError):
                        m._incline_approach_output_settings()
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_attachment_cases():
    """Incline transitions and wall/ceiling isolation; no flight commands."""
    from dataclasses import replace
    import math
    import unittest
    from unittest.mock import Mock

    from px4_wall_ceiling_control.domain.geometry import (hover_and_pitched_quaternions,
        quaternion_angle, quaternion_multiply, rotate_vector)
    from px4_wall_ceiling_control.domain.incline_attachment import InclineAttachment, InclineFeedback, InclineSettings


    def pose(deg):
        return hover_and_pitched_quaternions(0., math.radians(deg))[1]


    class InclineLogicTests(unittest.TestCase):
        def setUp(self):
            self.settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            self.c = InclineAttachment(self.settings, .85)
            self.f = InclineFeedback(10., pose(0), (0., 0., 0.), 2., 0., 0., 10.,
                front=.4, top=.5, top_stamp=10., front_valid=True, top_valid=True,
                pose_valid=True, control_valid=True, applied_q=pose(0), applied_thrust=.49,
                output_valid=True, output_stamp=10.)
            self.assertTrue(self.c.start(self.f, pose(0), .49))

        def tick(self, **changes):
            now = self.f.now + .02
            self.f = replace(self.f, now=now, pose_stamp=now, top_stamp=now,
                output_stamp=now, q=self.c.q, applied_q=self.c.q, applied_thrust=self.c.thrust)
            self.f = replace(self.f, **changes)
            self.c.step(self.f)

        def contact(self, angle=45):
            self.tick(front=.10)
            for _ in range(400):
                if self.c.tilt(self.c.q) >= math.radians(angle-6):
                    break
                self.tick()
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            for _ in range(27):
                self.tick(q=pose(angle), applied_q=pose(angle), top=.2)
            applied_q, applied_thrust = self.c.q, self.c.thrust
            self.tick(q=pose(angle), applied_q=pose(angle-9), top=.055)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertEqual(self.c.q, pose(angle))
            self.assertEqual(self.c.thrust, applied_thrust)
            for _ in range(45):
                self.tick(top=.055)
            self.assertEqual(self.c.phase, 'HOLD')

        def test_estimate_falls_back_without_position(self):
            self.tick()
            self.assertIsNone(self.c.estimated_angle)
            self.assertEqual(self.c.phase, 'APPROACH')

        def warm_still_pitch(self, error=9., top_valid=False):
            self.tick(front=.1)
            for _ in range(30):
                self.tick(q=pose(27), applied_q=pose(27+error), top=.2, top_valid=top_valid)
                if self.c.phase != 'SLOW_FLIP':
                    break

        def test_early_still_pitch_at_or_below_8deg_does_not_stop_or_hold(self):
            for error in (0., 4., 8.):
                self.setUp()
                self.warm_still_pitch(error)
                angle = self.c.flip_angle
                self.tick(q=pose(27), applied_q=pose(27+error), top=.055, top_valid=True)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')
                self.assertGreater(self.c.flip_angle, angle)

        def test_over_8deg_uses_recent_window_without_another_half_second_delay(self):
            self.warm_still_pitch(4.)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.tick(q=pose(27), applied_q=pose(36), top_valid=False)
            self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
            self.assertEqual(self.c.q, pose(36))

        def test_frozen_target_waits_without_top_or_angle_or_thrust_growth(self):
            self.warm_still_pitch()
            self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
            q, thrust = self.c.q, self.c.thrust
            for _ in range(60):
                self.tick(q=pose(27), applied_q=q, top_valid=False)
                self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
                self.assertEqual(self.c.q, q)
                self.assertEqual(self.c.thrust, thrust)
            self.tick(q=pose(27), applied_q=q, top=.069, top_valid=True)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertEqual(self.c.q, pose(27))

        def test_wait_requires_one_new_valid_strictly_below_7cm_frame(self):
            self.warm_still_pitch(top_valid=True)
            stamp = self.c.contact_top_stamp
            for changes in ({'top': .069, 'top_stamp': stamp},
                            {'top': .069, 'top_valid': False}, {'top': .070},
                            {'top': .071}, {'top': 0.}, {'top': math.nan}):
                self.tick(**dict({'q': pose(27), 'applied_q': pose(36), 'top_valid': True}, **changes))
                self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
            self.tick(q=pose(27), applied_q=pose(36), top=.069, top_valid=True)
            self.assertEqual(self.c.phase, 'HOLD')

        def test_contact_settle_lands_after_six_seconds_without_top_data(self):
            self.warm_still_pitch()
            entered = self.c.entered
            self.tick(now=entered+5.99, q=pose(27), top_valid=False)
            self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
            self.tick(now=entered+6., q=pose(27), top_valid=False)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('连续6秒未收到新的有效顶部雷达数据', self.c.fault)

        def test_contact_settle_renews_timeout_only_for_new_valid_frames(self):
            self.warm_still_pitch()
            new_sample = self.c.entered+5.
            self.tick(now=new_sample, top_stamp=new_sample, q=pose(27), top=.2, top_valid=True)
            self.tick(now=new_sample+5.99, top_stamp=new_sample, q=pose(27), top=.2, top_valid=True)
            self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
            self.tick(now=new_sample+6., top_stamp=new_sample, q=pose(27), top=.2, top_valid=True)
            self.assertEqual(self.c.phase, 'LAND')

        def test_moving_pitch_above_8deg_does_not_freeze_from_endpoints(self):
            self.tick(front=.1)
            for i in range(60):
                angle = 20.+1.2*math.sin(i*math.pi/12.5)
                self.tick(q=pose(angle), applied_q=pose(angle+9), top=.055)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_strict_one_degree_boundary_does_not_complete_search(self):
            self.tick(front=.1)
            self.c.flip_pitch_history = []
            for i in range(26):
                angle = 20.+i*.04
                self.tick(q=pose(angle), applied_q=pose(angle+9), top=.055)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_full_half_second_then_single_top_frame_can_hold_directly(self):
            self.tick(front=.1)
            for _ in range(25):
                self.tick(q=pose(27), applied_q=pose(36), top=.055)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.tick(q=pose(27), applied_q=pose(36), top=.055)
            self.assertEqual(self.c.phase, 'HOLD')

        def test_duplicate_and_gapped_pose_cannot_complete_window(self):
            self.tick(front=.1)
            stamp = self.f.pose_stamp
            for _ in range(30):
                self.tick(pose_stamp=stamp, q=pose(27), applied_q=pose(36), top=.055)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            for _ in range(20):
                self.tick(q=pose(27), applied_q=pose(36), top=.055)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.f = replace(self.f, now=self.f.now+.25)
            for _ in range(20):
                self.tick(q=pose(27), applied_q=pose(36), top=.055)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_pitch_over_13deg_aborts_immediately_in_flip_and_wait(self):
            for wait in (False, True):
                for error in (-13.001, 13.001):
                    self.setUp()
                    if wait:
                        self.warm_still_pitch()
                    else:
                        self.tick(front=.1)
                    self.tick(q=pose(27), applied_q=pose(27+error), top=.055, top_valid=True)
                    self.assertEqual(self.c.phase, 'LAND')
                    self.assertIn('13.000deg', self.c.fault)

        def test_exactly_13deg_does_not_abort(self):
            self.tick(front=.1)
            self.tick(q=pose(27), applied_q=pose(40), top_valid=False)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertFalse(self.c.fault)

        def test_wait_keeps_feedback_cancel_and_height_guards(self):
            for changes in ({'pose_valid': False}, {'output_valid': False}):
                self.setUp(); self.warm_still_pitch()
                self.tick(**changes)
                self.assertEqual(self.c.phase, 'LAND')
            self.setUp(); self.warm_still_pitch()
            self.c.step(self.f, cancel=True)
            self.assertEqual(self.c.phase, 'LAND')
            self.setUp(); self.warm_still_pitch()
            for _ in range(12):
                self.tick(q=pose(27), applied_q=pose(36), height=1.69, top_valid=False)
            self.assertEqual(self.c.phase, 'LAND')

        def test_estimate_plane_and_reject_outlier(self):
            for i in range(10):
                self.tick(x=i*.012, y=0., top=.5+i*.012)
            self.assertAlmostEqual(self.c.estimated_angle, math.pi/4)
            self.tick(x=.12, y=0., top=.9)
            self.assertIsNone(self.c.estimated_angle)

        def test_estimated_infeasible_plane_lands(self):
            self.c.s = replace(self.settings, friction_coefficient=.3)
            for i in range(10):
                self.tick(x=i*.012, y=0., top=.5+i*.012)
                if self.c.phase != 'APPROACH':
                    break
            self.assertEqual(self.c.phase, 'LAND')

        def test_contact_angle_is_recorded(self):
            self.contact(45)
            self.assertAlmostEqual(self.c.contact_angle, self.c.tilt(self.c.contact_q), places=2)

        def test_hold_ignores_optional_friction_support_estimate(self):
            self.contact()
            self.c.required_thrust = self.c.thrust+.01
            self.tick()
            self.assertEqual(self.c.phase, 'HOLD')

        def test_requires_explicit_calibration_and_enable(self):
            self.assertTrue(InclineSettings().error(.85))
            self.assertTrue(replace(self.settings, enabled=False).error(.85))
            for value in (0., .1, .9, math.nan, '0.7', True):
                self.assertTrue(replace(self.settings, flip_thrust_max=value).error(.85))
            self.assertFalse(self.settings.error(.85))

        def test_invalid_parameter_geometry_and_budget(self):
            for changes in ({'flip_pitch_rate_deg_s': 20.}, {'flip_max_tilt_deg': 90.},
                            {'flip_trigger_distance_m': 2.1},
                            {'top_contact_hold_s': 2., 'contact_settle_timeout_s': 1.},
                            {'flip_duration_timeout_s': 5.}):
                self.assertTrue(replace(self.settings, **changes).error(.85))

        def test_contact_at_unknown_angles_and_return_to_hover(self):
            for angle in (30, 45, 60):
                self.setUp()
                self.contact(angle)
                self.c.step(self.f, detach=True)
                self.assertEqual(self.c.phase, 'RETURN')
                for _ in range(900):
                    self.tick(top_valid=False)
                    if self.c.phase in ('EXIT', 'LAND'):
                        break
                self.assertEqual(self.c.phase, 'EXIT', (angle, self.c.reason))
                self.assertFalse(self.c.fault)
                self.assertLessEqual(self.c.tilt(self.c.q), math.radians(5))

        def test_hold_does_not_freeze_or_emit_motor_outputs(self):
            self.contact()
            q, thrust = self.c.q, self.c.thrust
            for _ in range(20):
                self.tick(top=.064)
            self.assertEqual(self.c.q, q)
            self.assertEqual(self.c.thrust, thrust)

        def test_out_of_bounds_output_hands_over_in_every_active_phase(self):
            for phase in ('APPROACH', 'SLOW_FLIP', 'CONTACT_SETTLE', 'HOLD',
                          'RETURN', 'RECOVER', 'EXIT'):
                for thrust in (.05, .8, math.nan):
                    self.setUp()
                    self.c.phase = phase
                    self.tick(applied_thrust=thrust)
                    self.assertEqual(self.c.phase, 'LAND', (phase, thrust))
                    self.assertTrue(self.c.fault)

        def test_single_contact_sample_enters_hold_without_confirmation_window(self):
            self.tick(front=.1)
            self.c._flip_search_complete = Mock(return_value=True)
            self.tick(top=.055)
            stamp = self.f.top_stamp
            for _ in range(45):
                self.tick(top_stamp=stamp)
            self.assertEqual(self.c.phase, 'HOLD')
            for _ in range(10):
                self.tick(top_stamp=stamp)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertFalse(self.c.fault)

        def test_large_yaw_error_does_not_pause_flip_support_or_timeout(self):
            self.tick(front=.1)
            yaw = (0., 0., math.sin(math.radians(20.)/2), math.cos(math.radians(20.)/2))
            initial_angle, initial_t = self.c.flip_angle, self.c.thrust
            for _ in range(10):
                previous = self.c.flip_angle
                self.tick(q=yaw)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')
                self.assertGreater(self.c.flip_angle, previous)
                self.assertGreater(quaternion_angle(self.c.q, yaw), math.radians(10.))
            self.assertGreater(self.c.flip_angle, initial_angle)
            self.assertGreater(self.c.thrust, initial_t)
            self.f = replace(self.f, now=self.c.entered+8.01)
            self.c.step(self.f)
            self.assertEqual(self.c.phase, 'LAND')

        def test_proposed_attitude_error_does_not_block_flip_increment(self):
            self.tick(front=.1)
            self.c.flip_rate = math.radians(10.)
            yaw = (0., 0., math.sin(math.radians(9.999)/2), math.cos(math.radians(9.999)/2))
            self.assertLess(quaternion_angle(self.c.q, yaw), math.radians(10.))
            self.tick(q=yaw)
            self.assertGreater(self.c.flip_angle, 0.)
            self.assertGreater(quaternion_angle(self.c.q, yaw), math.radians(10.))

        def test_no_contact_tilt_cap_aborts(self):
            self.tick(front=.1)
            self.tick(q=pose(65))
            self.assertEqual(self.c.phase, 'LAND')

        def test_no_contact_thrust_cap_aborts(self):
            self.tick(front=.1)
            self.tick(applied_thrust=.75)
            self.assertEqual(self.c.phase, 'LAND')

        def test_contact_stops_on_boundary_without_extra_increment(self):
            self.tick(front=.1)
            self.c._flip_search_complete = Mock(return_value=True)
            self.tick(top=.055, q=pose(65), applied_q=pose(65), applied_thrust=.75)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertAlmostEqual(self.c.thrust, .75)

        def test_missing_top_during_flip_continues_search(self):
            self.tick(front=.1)
            self.tick(top_valid=False)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertFalse(self.c.fault)

        def test_one_frame_below_7cm_holds_without_settle_or_rate_confirmation(self):
            self.tick(front=.1)
            self.c._flip_search_complete = Mock(return_value=True)
            self.tick(top=.069, q=pose(5), body_rate=(0., math.radians(100.), 0.))
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertEqual(self.c.q, pose(5))
            self.assertEqual(self.c.thrust, self.f.applied_thrust)
            self.assertTrue(self.c.contact_seen)
            self.assertFalse(self.c.fault)

        def test_7cm_boundary_and_invalid_top_do_not_enter_hold(self):
            self.tick(front=.1)
            self.c._flip_search_complete = Mock(return_value=True)
            for distance, valid in ((.071, True), (.070, True), (.069, False),
                                    (math.nan, False), (math.inf, False)):
                self.tick(top=distance, top_valid=valid)
                self.assertEqual(self.c.phase, 'CONTACT_SETTLE')
                self.assertFalse(self.c.contact_seen)
                self.assertFalse(self.c.fault)
            self.tick(top=.069, top_valid=True)
            self.assertEqual(self.c.phase, 'HOLD')

        def test_approach_ignores_both_range_interruptions_but_not_timeout(self):
            for _ in range(100):
                self.tick(front_valid=False, top_valid=False, front=math.nan, top=math.nan)
            self.assertEqual(self.c.phase, 'APPROACH')
            self.assertFalse(self.c.fault)
            self.f = replace(self.f, now=self.c.entered+20.01)
            self.c.step(self.f)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertEqual(self.c.fault, '接近超时')

        def test_one_real_18cm_frame_latches_flip_through_range_loss(self):
            self.tick(front=.18, front_valid=False)
            self.assertEqual(self.c.phase, 'APPROACH')
            self.tick(front=.180000007, front_valid=True)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            for _ in range(100):
                self.tick(front=math.nan, top=math.nan, front_valid=False, top_valid=False)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertFalse(self.c.fault)

        def test_one_frame_hold_remains_latched_through_range_interruption(self):
            self.tick(front=.18)
            self.c._flip_search_complete = Mock(return_value=True)
            self.tick(top=.055)
            self.assertEqual(self.c.phase, 'HOLD')
            for _ in range(150):
                self.tick(front_valid=False, top_valid=False)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertFalse(self.c.fault)
            for _ in range(45):
                self.tick(front_valid=False, top_valid=True, top=.055)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertFalse(self.c.fault)

        def test_return_zero_goal_at_seven_degrees_and_ten_degrees_per_second(self):
            self.contact(30)
            self.c.step(self.f, detach=True)
            self.tick()
            planner = self.c.planner
            planner.step = Mock(return_value=planner.angle)

            for tilt, rate in ((7.01, 10.), (7., 10.01)):
                self.tick(q=pose(tilt), body_rate=(0., 0., math.radians(rate)))
                self.assertGreater(planner.step.call_args[0][1], 0.)

            self.tick(q=pose(7.), body_rate=(0., 0., math.radians(10.)))
            self.assertEqual(planner.step.call_args[0][1], 0.)
            self.assertEqual(self.c.phase, 'RETURN')

        def test_return_and_recovery_finish_without_either_range(self):
            self.contact(30)
            self.c.step(replace(self.f, front_valid=False, top_valid=False), detach=True)
            self.assertEqual(self.c.phase, 'RETURN')
            for _ in range(900):
                self.tick(front_valid=False, top_valid=False)
                if self.c.phase in ('EXIT', 'LAND'):
                    break
            self.assertEqual(self.c.phase, 'EXIT', self.c.reason)
            self.assertFalse(self.c.fault)

        def test_abort_during_contact_latches_land_without_restart(self):
            self.contact()
            q, thrust = self.c.q, self.c.thrust
            self.c.abort(self.f, 'cancel')
            self.assertEqual(self.c.phase, 'LAND')
            began = self.c.entered
            self.c.abort(replace(self.f, now=self.f.now+1), 'cancel again')
            self.assertEqual(self.c.entered, began)
            self.assertEqual(self.c.fault, 'cancel')
            self.assertEqual((self.c.q, self.c.thrust), (q, thrust))
            self.f = replace(self.f, now=began+10.01)
            self.c.step(self.f)
            self.assertEqual(self.c.phase, 'LAND')

        def test_hold_ignores_top_range_loss_and_distance(self):
            self.contact()
            for _ in range(100):
                self.tick(top_valid=False)
            self.assertEqual(self.c.phase, 'HOLD')
            for distance in (.081, .5, 5.):
                for _ in range(20):
                    self.tick(top=distance)
                self.assertEqual(self.c.phase, 'HOLD')
            self.assertFalse(self.c.fault)

        def test_hold_ignores_body_rate_with_locked_attitude(self):
            self.contact()
            self.tick(body_rate=(0., math.radians(100.), 0.))
            self.assertEqual(self.c.phase, 'HOLD')

        def test_hold_attitude_error_above_10_degrees_lands_immediately(self):
            self.contact(45)
            locked_angle = math.degrees(self.c.tilt(self.c.contact_q))
            self.tick(q=pose(locked_angle + 9.99))
            self.assertEqual(self.c.phase, 'HOLD')
            self.tick(q=pose(locked_angle + 10.01))
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('HOLD', self.c.fault)

        def test_hold_follows_twist_about_frozen_contact_axis(self):
            for angle in (30, 45, 60):
                self.setUp()
                self.contact(angle)
                reference, thrust = self.c.contact_q, self.c.thrust
                locked_z = rotate_vector(reference, (0., 0., 1.))
                for twist_deg in (30, 90, 179, -179, -90, 270):
                    half = math.radians(twist_deg)/2.
                    measured = quaternion_multiply(reference,
                        (0., 0., math.sin(half), math.cos(half)))
                    self.tick(q=measured, top_valid=False)
                    self.assertEqual(self.c.phase, 'HOLD', (angle, twist_deg))
                    self.assertLess(quaternion_angle(self.c.q, measured), 1e-7)
                    self.assertEqual(self.c.contact_q, reference)
                    self.assertEqual(self.c.thrust, thrust)
                    for a, b in zip(rotate_vector(self.c.q, (0., 0., 1.)), locked_z):
                        self.assertAlmostEqual(a, b, places=12)
                    self.tick(q=tuple(-v for v in measured))
                    self.assertEqual(self.c.phase, 'HOLD')
                    self.assertLess(quaternion_angle(self.c.q, measured), 1e-7)

        def test_hold_axis_limit_is_independent_of_twist_and_keeps_reference(self):
            self.contact(30)
            reference = self.c.contact_q
            half = math.radians(120)/2.
            twist = (0., 0., math.sin(half), math.cos(half))
            for deviation in (6., 9.99, 10., 10.01):
                measured = quaternion_multiply(
                    quaternion_multiply(reference, pose(deviation)), twist)
                self.tick(q=measured)
                self.assertEqual(self.c.phase, 'LAND' if deviation > 10. else 'HOLD')
                self.assertEqual(self.c.contact_q, reference)
                if deviation <= 10.:
                    expected = quaternion_multiply(reference, twist)
                    self.assertLess(quaternion_angle(self.c.q, expected), 1e-7)
            self.assertIn('Z轴', self.c.fault)

        def test_hold_world_yaw_jump_that_moves_contact_axis_still_lands(self):
            self.contact(45)
            world_yaw = hover_and_pitched_quaternions(math.radians(131.), 0.)[0]
            self.tick(q=quaternion_multiply(world_yaw, self.c.contact_q))
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('Z轴', self.c.fault)

        def test_hold_explicit_detach_without_top_range_still_returns(self):
            self.contact()
            self.f = replace(self.f, top_valid=False)
            self.c.step(self.f, detach=True)
            self.assertEqual(self.c.phase, 'RETURN')

        def test_flip_starts_at_18cm_not_above(self):
            self.tick(front=.1801)
            self.assertEqual(self.c.phase, 'APPROACH')
            self.tick(front=.18)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_abort_from_every_active_phase_requests_land(self):
            for phase in self.c.ACTIVE:
                self.setUp()
                self.c.phase = phase
                self.c.abort(self.f, 'failure')
                self.assertEqual(self.c.phase, 'LAND', phase)
                self.assertEqual(self.c.fault, 'failure')

        def test_missing_pose_or_output_requests_fault_handover(self):
            self.tick(front=.1)
            self.tick(pose_valid=False)
            self.assertEqual(self.c.phase, 'LAND')
            self.setUp()
            self.tick(front=.1)
            self.tick(output_valid=False)
            self.assertEqual(self.c.phase, 'LAND')

        def test_replayed_output_does_not_seed_return_velocity(self):
            self.contact()
            self.c.step(self.f, detach=True)
            stamp = self.f.output_stamp
            for _ in range(10):
                self.tick(output_stamp=stamp)
            self.assertIsNone(self.c.planner)

        def test_clock_reversal_requests_handover(self):
            self.c.step(replace(self.f, now=9.))
            self.assertEqual(self.c.phase, 'LAND')

        def test_motion_step_is_bounded_after_stall(self):
            self.tick(front=.1)
            before = self.c.q
            self.f = replace(self.f, now=self.f.now+1., output_stamp=self.f.now+1.)
            self.c.step(self.f)
            self.assertLessEqual(quaternion_angle(before, self.c.q), math.radians(.5)+1e-8)


    class InclineFlipSupportTests(unittest.TestCase):
        def setUp(self):
            InclineLogicTests.setUp(self)
            # These regressions isolate feedback/search behavior without entry boost.
            self.settings = replace(self.settings, flip_entry_boost=0.)
            self.c.s = self.settings

        tick = InclineLogicTests.tick
        def test_descent_compensation_and_search_continue_with_large_yaw_error(self):
            self.tick(front=.18)
            yaw = (0., 0., math.sin(math.radians(20.)/2), math.cos(math.radians(20.)/2))
            for _ in range(10):
                self.tick(q=yaw, applied_q=pose(0), height=1.95, vz=-.4)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertGreater(self.c.flip_angle, 0.)
            self.assertAlmostEqual(self.c.thrust, .53)
            self.assertGreater(self.c.flip_pressure_thrust, .49)

        def test_delayed_output_echo_cannot_reset_internal_support_ramp(self):
            self.tick(front=.18)
            for _ in range(20):
                previous = self.c.thrust
                self.tick(applied_thrust=.49, height=1.95, vz=-.4)
                self.assertLessEqual(self.c.thrust-previous, .004+1e-9)
            self.assertAlmostEqual(self.c.thrust, .57)
            self.assertAlmostEqual(self.c.flip_support_correction, .08)

        def test_level_no_descent_preserves_slow_search_ramp(self):
            self.tick(front=.18)
            for _ in range(20):
                self.tick(q=pose(0), height=2., vz=0., applied_thrust=.49)
            self.assertLessEqual(self.c.thrust, .49+.03*.4+1e-9)
            self.assertGreater(self.c.thrust, .500)

        def test_takeover_height_loss_is_not_erased_at_flip_entry(self):
            self.tick(front=.18, height=1.9)
            self.tick(height=1.9, vz=0.)
            self.assertEqual(self.c.reference_height, 2.)
            self.assertAlmostEqual(self.c.flip_support_requested, .52)

        def test_descent_correction_releases_when_vertical_motion_recovers(self):
            self.tick(front=.18)
            for _ in range(20):
                self.tick(q=pose(0), applied_thrust=.49, height=1.95, vz=-.4)
            high = self.c.thrust
            for _ in range(10):
                self.tick(q=pose(0), applied_thrust=.49, height=2., vz=.2)
            self.assertLess(self.c.thrust, high)
            self.assertGreaterEqual(self.c.thrust, self.c.flip_entry_thrust)

        def test_support_respects_collective_cap_and_contact_freezes_sent_value(self):
            self.tick(front=.18, applied_thrust=.74)
            self.c._flip_search_complete = Mock(return_value=True)
            self.tick(height=1.9, vz=-.4)
            self.assertLessEqual(self.c.thrust, .75)
            self.tick(top=.055, applied_thrust=.742, height=1.9, vz=-.4)
            self.assertEqual(self.c.phase, 'HOLD')
            self.assertAlmostEqual(self.c.thrust, .742)
            self.tick(height=1.8, vz=-.6, applied_thrust=.742)
            self.assertAlmostEqual(self.c.thrust, .742)

        def test_nonfinite_vertical_feedback_aborts_before_compensating(self):
            for change in ({'height': math.nan}, {'vz': math.inf}):
                self.setUp(); self.tick(front=.18)
                thrust = self.c.thrust
                self.tick(**change)
                self.assertEqual(self.c.phase, 'LAND')
                self.assertEqual(self.c.thrust, thrust)

        def test_support_parameters_reject_excess_and_nonfinite(self):
            for change in ({'flip_support_slew_per_s': .6},
                           {'flip_support_slew_per_s': .01},
                           {'flip_support_velocity_kp': .6},
                           {'flip_support_height_kp': .6},
                           {'flip_support_correction_max': .13},
                           {'flip_support_velocity_kp': math.nan}):
                self.assertTrue(replace(self.settings, **change).error(.85))


    class InclineEntryBoostTests(unittest.TestCase):
        setUp = InclineLogicTests.setUp
        tick = InclineLogicTests.tick

        def test_front_gate_starts_both_boost_and_angular_search_without_entry_step(self):
            for _ in range(10):
                self.tick(front=.181)
            self.assertEqual(self.c.phase, 'APPROACH')
            self.assertEqual(self.c.flip_boost_elapsed, 0.)
            self.tick(front=.18)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertAlmostEqual(self.c.thrust, .49)
            self.assertEqual(self.c.flip_boost_value, 0.)
            entry_q = self.c.q
            self.tick()
            self.assertGreater(self.c.thrust, .49)
            self.assertGreater(quaternion_angle(entry_q, self.c.q), 0.)

        def test_level_flight_reaches_collective_boost_without_waiting_for_descent(self):
            self.tick(front=.18)
            for _ in range(20):
                previous = self.c.thrust
                self.tick(q=pose(0), height=2., vz=0., applied_thrust=.49)
                self.assertLessEqual(abs(self.c.thrust-previous), .004+1e-9)
            self.assertAlmostEqual(self.c.flip_boost_value, .04)
            self.assertAlmostEqual(self.c.thrust, .53)
            self.assertGreater(quaternion_angle(self.c.flip_seed, self.c.q), 0.)

        def test_boost_and_descent_share_one_correction_budget(self):
            self.tick(front=.18)
            for _ in range(25):
                self.tick(q=pose(0), height=1.95, vz=-.4, applied_thrust=.49)
            self.assertAlmostEqual(self.c.flip_boost_value, .04)
            self.assertAlmostEqual(self.c.flip_support_correction, .08)
            self.assertAlmostEqual(self.c.flip_support_requested, .57)
            self.assertAlmostEqual(self.c.thrust, .57)

        def test_ascending_feedback_can_cancel_entry_boost(self):
            self.tick(front=.18)
            for _ in range(20):
                self.tick(q=pose(0), height=2., vz=.3, applied_thrust=.49)
            self.assertLess(self.c.flip_support_correction, 0.)
            self.assertLessEqual(self.c.thrust, .49+.03*.4+1e-9)

        def test_early_contact_freezes_sent_thrust_and_stops_boost(self):
            self.tick(front=.18)
            self.c._flip_search_complete = Mock(return_value=True)
            for _ in range(5):
                self.tick()
            elapsed, boost = self.c.flip_boost_elapsed, self.c.flip_boost_value
            self.tick(top=.055, applied_thrust=.497)
            self.assertEqual(self.c.phase, 'HOLD')
            for _ in range(25):
                self.tick()
            self.assertEqual(self.c.flip_boost_elapsed, elapsed)
            self.assertEqual(self.c.flip_boost_value, boost)
            self.assertAlmostEqual(self.c.thrust, .497)

        def test_invalid_feedback_stops_boost_before_output_change(self):
            for changes in ({'output_valid': False}, {'pose_valid': False},
                            {'control_valid': False}):
                self.setUp(); self.tick(front=.18); self.tick()
                previous = self.c.thrust, self.c.flip_boost_elapsed
                self.tick(**changes)
                self.assertEqual(self.c.phase, 'LAND')
                self.assertEqual((self.c.thrust, self.c.flip_boost_elapsed), previous)

        def test_stall_cannot_skip_boost_ramp(self):
            self.tick(front=.18)
            self.tick(now=self.f.now+1.)
            self.assertAlmostEqual(self.c.flip_boost_elapsed, .05)
            self.assertLessEqual(self.c.thrust-.49, .01+1e-9)
            self.assertLess(self.c.flip_boost_value, .04)

        def test_invalid_boost_settings_are_rejected_and_zero_disables_feedforward(self):
            for changes in ({'flip_entry_boost': -.01}, {'flip_entry_boost': .081},
                            {'flip_entry_boost': math.nan}, {'flip_entry_boost': True},
                            {'flip_entry_boost_rise_s': 0.},
                            {'flip_entry_boost_rise_s': .1},
                            {'flip_entry_boost_rise_s': 8.}):
                self.assertTrue(replace(self.settings, **changes).error(.85))
            self.assertFalse(replace(self.settings, flip_entry_boost=0.).error(.85))


    class InclineFlipAbortTests(unittest.TestCase):
        def setUp(self):
            self.c = InclineAttachment(InclineSettings(enabled=True, flip_thrust_max=.75), .85)
            self.f = InclineFeedback(10., pose(0), (0., 0., 0.), 2., 0., 0., 10.,
                front=.18, top=.5, top_stamp=10., front_valid=True, top_valid=True,
                pose_valid=True, control_valid=True, applied_q=pose(0), applied_thrust=.49,
                output_valid=True, output_stamp=10.)
            self.assertTrue(self.c.start(self.f, pose(0), .49))
            self.c.step(self.f)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        @staticmethod
        def rotation(roll=0., pitch=0., yaw=0.):
            r, p, y = (math.radians(v)/2 for v in (roll, pitch, yaw))
            return quaternion_multiply((0., 0., math.sin(y), math.cos(y)),
                quaternion_multiply((0., math.sin(p), 0., math.cos(p)),
                                    (math.sin(r), 0., 0., math.cos(r))))

        def tick(self, **changes):
            now = self.f.now+.02
            self.f = replace(self.f, now=now, pose_stamp=now, output_stamp=now,
                top_stamp=now, q=pose(0), applied_q=pose(0), height=2., top=.5)
            self.f = replace(self.f, **changes)
            self.c.step(self.f)

        def test_sustained_roll_or_height_loss_aborts_and_latches(self):
            for changes, reason in (({'q': self.rotation(roll=15.)}, '横滚'),
                                    ({'height': 1.69}, '掉高')):
                self.setUp()
                for _ in range(10):
                    self.tick(**changes)
                    self.assertEqual(self.c.phase, 'SLOW_FLIP')
                q, thrust = self.c.q, self.c.thrust
                self.tick(**changes)
                self.assertEqual(self.c.phase, 'LAND')
                self.assertIn(reason, self.c.fault)
                self.assertEqual((self.c.q, self.c.thrust), (q, thrust))
                self.tick()
                self.assertEqual(self.c.phase, 'LAND')
                self.assertFalse(self.c.start(self.f, pose(0), .49))

        def test_transient_deviation_recovers_and_clears_confirmation(self):
            for changes in ({'q': self.rotation(roll=15.)},
                            {'height': 1.69}):
                self.setUp()
                for _ in range(9):
                    self.tick(**changes)
                self.tick()
                for _ in range(9):
                    self.tick(**changes)
                self.assertEqual(self.c.phase, 'SLOW_FLIP')
                self.assertFalse(self.c.fault)

        def test_duplicate_pose_sample_does_not_accumulate_confirmation(self):
            for _ in range(30):
                self.tick(q=self.rotation(roll=15.), height=1.69, pose_stamp=10.)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_pose_gap_restarts_confirmation_window(self):
            self.tick(q=self.rotation(roll=15.))
            self.tick(q=self.rotation(roll=15.), pose_stamp=self.f.pose_stamp+.30)
            stamp = self.f.pose_stamp
            for i in range(1, 10):
                self.tick(q=self.rotation(roll=15.), pose_stamp=stamp+.02*i)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.tick(q=self.rotation(roll=15.), pose_stamp=stamp+.20)
            self.assertEqual(self.c.phase, 'LAND')

        def test_below_threshold_and_height_increase_do_not_abort(self):
            for _ in range(30):
                self.tick(q=self.rotation(roll=9.9, pitch=7.9), height=1.701)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            for _ in range(30):
                self.tick(height=2.5)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_matching_large_flip_angle_is_not_pitch_error(self):
            q = self.rotation(roll=3., pitch=55.)
            self.c.q = q
            for _ in range(20):
                self.tick(q=q, applied_q=q)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertFalse(self.c.fault)

        def test_published_target_is_used_instead_of_planned_attitude(self):
            self.c.q = self.rotation(pitch=20.)
            for _ in range(20):
                self.tick(q=pose(0), applied_q=pose(0))
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_yaw_error_alone_retains_existing_pause_behavior(self):
            for _ in range(30):
                self.tick(q=self.rotation(yaw=40.))
            self.assertEqual(self.c.phase, 'SLOW_FLIP')
            self.assertFalse(self.c.fault)

        def test_height_baseline_is_flip_entry_not_approach_entry(self):
            self.c = InclineAttachment(self.c.s, .85)
            self.assertTrue(self.c.start(self.f, pose(0), .49))
            self.tick(height=1.)
            self.assertEqual(self.c.flip_entry_height, 1.)
            for _ in range(15):
                self.tick(height=.9)
            self.assertEqual(self.c.phase, 'SLOW_FLIP')

        def test_confirmed_fault_has_priority_over_new_contact(self):
            for _ in range(10):
                self.tick(q=self.rotation(roll=15.))
            self.tick(q=self.rotation(roll=15.), top=.055)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('横滚', self.c.fault)

        def test_new_height_guard_is_not_applied_in_other_phases(self):
            # Existing phase mechanics initialize RETURN/RECOVER through the real path.
            for phase in ('APPROACH', 'HOLD', 'RETURN', 'RECOVER', 'EXIT'):
                with self.subTest(phase=phase):
                    fixture = InclineLogicTests()
                    fixture.setUp()
                    if phase != 'APPROACH':
                        fixture.contact(30)
                    if phase in ('RETURN', 'RECOVER', 'EXIT'):
                        fixture.c.step(fixture.f, detach=True)
                        if phase in ('RECOVER', 'EXIT'):
                            for _ in range(900):
                                fixture.tick(top_valid=False)
                                if fixture.c.phase == phase:
                                    break
                            self.assertEqual(fixture.c.phase, phase)
                    elif phase == 'CONTACT_SETTLE':
                        fixture.c._enter('CONTACT_SETTLE', fixture.f.now, 'test')
                    fixture.c._flip_motion_fault = Mock(side_effect=AssertionError('flip guard outside flip'))
                    fixture.c.flip_entry_height = fixture.f.height
                    for _ in range(15):
                        fixture.tick(height=fixture.c.flip_entry_height-.4)
                    self.assertNotEqual(fixture.c.phase, 'LAND', (phase, fixture.c.reason))
                    self.assertFalse(fixture.c.fault)
                    fixture.c._flip_motion_fault.assert_not_called()
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_console_cases():
    import copy
    import unittest
    from unittest.mock import Mock
    from test_wall import _wall_console_cases
    server = _wall_console_cases().server

    class InclineConsoleTests(unittest.TestCase):
        def setUp(self):
            values = dict(runtime=dict(enabled=True), state=dict(connected=True, armed=True, mode='POSCTL'), wall=dict(incline_ready=True), operator=dict(mode=1), phase='IDLE', owner=0, kill=dict(valid=True, active=False), odom={}, estimator={})
            self.data = {'status': {k: dict(fresh=True, value=v) for k,v in values.items()}}
            self.runtime = server.RemoteRuntime.__new__(server.RemoteRuntime)
            self.runtime.state = Mock(snapshot=lambda: self.data)

        def test_start_and_every_stale_source(self):
            self.runtime._incline_gate()
            for key in self.data['status']:
                self.data['status'][key]['fresh'] = False
                with self.assertRaises(ValueError): self.runtime._incline_gate()
                self.data['status'][key]['fresh'] = True

        def test_uncalibrated_busy_and_kill_rejected(self):
            for key,field,value in [('wall','incline_ready',False),('runtime','enabled',False),('kill','active',True),('state','armed',False),('operator','mode',2)]:
                old = copy.deepcopy(self.data)
                self.data['status'][key]['value'][field] = value
                with self.assertRaises(ValueError): self.runtime._incline_gate()
                self.data = old

        def test_detach_requires_actual_incline_hold(self):
            self.data['status']['state']['value']['mode'] = 'OFFBOARD'
            self.data['status']['wall']['value'].update(incline_active=True, incline_phase='HOLD',detach_ready=True)
            self.runtime._incline_gate(detach=True)
            for field,value in [('incline_active',False),('incline_phase','RETURN'),('detach_ready',False)]:
                old = copy.deepcopy(self.data)
                self.data['status']['wall']['value'][field] = value
                with self.assertRaises(ValueError): self.runtime._incline_gate(detach=True)
                self.data = old
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_detach_yaw_cases():
    """Receipt-time measured yaw guard; no flight commands or live ROS nodes."""
    from dataclasses import replace
    import math
    import unittest

    fixtures = _incline_attachment_cases()
    from px4_wall_ceiling_control.domain.geometry import hover_and_pitched_quaternions


    def attitude(yaw, pitch=30):
        return hover_and_pitched_quaternions(math.radians(yaw), math.radians(pitch))[1]


    class DetachYawLogicTests(unittest.TestCase):
        def setUp(self):
            fixture = fixtures.InclineLogicTests()
            fixture.setUp()
            self.c, self.f = fixture.c, fixture.f
            self.c.phase = 'HOLD'
            self.c.q = self.c.contact_q = attitude(0)
            self.c.thrust = .49
            self.f = replace(self.f, q=attitude(0), applied_q=attitude(0),
                             top_valid=False)

        def begin(self, yaw=0, target_yaw=None):
            self.f = replace(self.f, q=attitude(yaw),
                applied_q=attitude(yaw if target_yaw is None else target_yaw))
            self.c._return(self.f)
            self.assertEqual(self.c.phase, 'RETURN')

        def step(self, yaw, phase=None):
            if phase:
                self.c.phase = phase
            now = self.f.now+.02
            self.f = replace(self.f, now=now, pose_stamp=now,
                             output_stamp=now, q=attitude(yaw))
            self.c.step(self.f)

        def test_baseline_is_measured_yaw_not_target_yaw(self):
            self.begin(yaw=15, target_yaw=70)
            self.assertAlmostEqual(self.c.detach_yaw_reference, math.radians(15))
            self.assertEqual(self.c.detach_yaw_reference_stamp, self.f.pose_stamp)
            self.assertEqual(self.c.detach_yaw_request_at, self.f.now)

        def test_strict_positive_and_negative_30_degree_boundary(self):
            for yaw, abort in ((29.99, False), (30., False), (30.001, True),
                               (-30., False), (-30.001, True), (50.528, True)):
                with self.subTest(yaw=yaw):
                    self.setUp()
                    self.begin()
                    self.step(yaw)
                    self.assertEqual(self.c.phase == 'LAND', abort)
                    if abort:
                        self.assertIn('超过30度', self.c.fault)
                        self.assertIn('基准0.000', self.c.fault)

        def test_wrapped_yaw_uses_shortest_angle(self):
            for start, end, abort in ((179, -179, False), (-179, 179, False),
                                      (179, -151, False), (179, -150.99, True)):
                with self.subTest(start=start, end=end):
                    self.setUp()
                    self.begin(start)
                    self.step(end)
                    self.assertEqual(self.c.phase == 'LAND', abort)

        def test_reference_does_not_follow_subthreshold_drift(self):
            self.begin()
            self.step(16)
            self.assertEqual(self.c.phase, 'RETURN')
            self.step(32)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertEqual(self.c.detach_yaw_reference, 0.)

        def test_duplicate_latch_does_not_replace_receipt_sample(self):
            self.assertTrue(self.c.latch_detach_yaw(self.f))
            later = replace(self.f, q=attitude(8), now=10.1, pose_stamp=10.1)
            self.assertTrue(self.c.latch_detach_yaw(later))
            self.assertEqual(self.c.detach_yaw_reference, 0.)
            self.assertEqual(self.c.detach_yaw_request_at, 10.)

        def test_invalid_receipt_pose_cannot_seed_a_baseline(self):
            for f in (replace(self.f, pose_valid=False), replace(self.f, pose_stamp=0),
                      replace(self.f, q=(math.nan, 0., 0., 1.))):
                self.setUp()
                self.assertFalse(self.c.latch_detach_yaw(f))
                self.assertEqual(self.c.phase, 'LAND')
                self.assertIsNone(self.c.detach_yaw_reference)

        def test_guard_already_active_between_receipt_and_return_entry(self):
            self.assertTrue(self.c.latch_detach_yaw(self.f))
            self.step(31)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('偏航', self.c.fault)

        def test_new_task_starts_without_old_yaw_baseline(self):
            self.begin(15)
            new = type(self.c)(self.c.s, .85)
            self.assertIsNone(new.detach_yaw_reference)

        def test_guard_does_not_extend_into_recovery(self):
            self.begin()
            self.c.recovery_started = self.f.now
            self.step(32, phase='RECOVER')
            self.assertEqual(self.c.phase, 'RECOVER')


    class DetachYawReceiptTests(unittest.TestCase):
        def setUp(self):
            boundary = _incline_integration_cases()
            self.b = boundary
            self.fixture = boundary.InclineBoundaryTests()
            self.fixture.setUp()
            self.addCleanup(self.fixture.doCleanups)
            self.n = self.fixture.node()
            self.fixture.feedback(self.n)
            f = self.n._incline_feedback_at(boundary.rospy.Time.now())
            self.assertTrue(self.n.incline.start(f, fixtures.pose(0), .49))
            self.n.incline.phase = 'HOLD'
            self.n.incline.q = self.n.incline.contact_q = attitude(15)
            self.n.state = boundary.W.STATE_WALL_HOLD
            self.fixture.feedback(self.n)

        def test_subscriber_captures_receipt_sample_before_next_control_tick(self):
            self.n._on_detach(self.b.Bool(data=True))
            self.assertTrue(self.n.detach_requested)
            self.assertEqual(self.n.incline.phase, 'HOLD')
            self.assertAlmostEqual(self.n.incline.detach_yaw_reference, math.radians(15))
            request = self.n.incline.detach_yaw_request_at
            self.fixture.clock += .02
            self.fixture.feedback(self.n)
            self.n.odom.pose.pose.orientation = self.b.Quaternion(*attitude(18))
            self.n._on_detach(self.b.Bool(data=True))  # repeated request must not reanchor
            self.n._incline_cycle(self.b.rospy.Time.now())
            self.assertEqual(self.n.incline.phase, 'RETURN')
            self.assertAlmostEqual(self.n.incline.detach_yaw_reference, math.radians(15))
            self.assertEqual(self.n.incline.detach_yaw_request_at, request)

        def test_stale_receipt_pose_requests_land_instead_of_later_reanchoring(self):
            self.n.odom.header.stamp = self.b.rospy.Time.from_sec(
                self.fixture.clock-self.n.odom_timeout_s-.01)
            self.n._on_detach(self.b.Bool(data=True))
            self.assertFalse(self.n.detach_requested)
            self.assertEqual(self.n.incline.phase, 'LAND')
            self.fixture.clock += .02
            self.fixture.feedback(self.n)
            self.n._incline_cycle(self.b.rospy.Time.now())
            self.assertTrue(self.n.abort_land_requested)
            status = self.n._incline_status(self.b.rospy.Time.now(), self.n.incline_feedback, True)
            self.assertTrue(status.abort_land_requested)
            self.assertIsNone(self.n.incline.detach_yaw_reference)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_integration_cases():
    """ROS boundary checks using the same fixtures as existing attachment tests."""
    import json
    import math
    import unittest
    from unittest import mock

    import rospy
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget, State
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Range
    from std_msgs.msg import String, Bool
    from px4_wall_ceiling_control.msg import OperatorCommand as O, WallPerchStatus as W, AttachmentControlCandidate as C, SensorHealth
    from px4_wall_ceiling_control.domain.geometry import quaternion_angle
    from px4_wall_ceiling_control.domain.incline_attachment import InclineSettings
    from test_wall import _attachment_safety_cases
    _shared = _attachment_safety_cases()
    WallDecision = _shared.WallDecision
    OutputMux = _shared.OutputMux
    from test_wall import _flight_handover_cases
    _shared = _flight_handover_cases()
    Manager = _shared.Manager
    Terminal = _shared.Terminal
    pose = _incline_attachment_cases().pose


    class InclineBoundaryTests(unittest.TestCase):
        def setUp(self):
            self.clock = 10.
            self.now = mock.patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.clock))
            self.now.start(); self.addCleanup(self.now.stop)
            self.params = {'/incline_attachment/enabled': True, '/incline_attachment/flip_thrust_max': .75,
                '~auto_approach': True, '~horizontal_velocity_enabled': True,
                '~decision_enabled': True, '~require_min_altitude': False, '~kill_guard_enabled': False}
            self.get = mock.patch.object(rospy, 'get_param', side_effect=lambda key, default=None: self.params.get(key, default))
            self.get.start(); self.addCleanup(self.get.stop)

        def node(self):
            with mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                n = WallDecision()
            n._prepare_horizontal_velocity = mock.Mock()
            n._prepare_horizontal_equilibrium = mock.Mock()
            n._horizontal_attitude = lambda now, q: q
            n._fill_horizontal_status = mock.Mock()
            n.horizontal_equilibrium = mock.Mock(ready=True, frozen=True)
            n.horizontal_prestream_attitude = pose(0)
            n.approach_takeover_thrust = .49
            n._entry_height = mock.Mock(return_value=2.)
            n._on_operator(O(mode=O.MODE_INCLINE, enable_control=True))
            self.assertTrue(n.incline_selected)
            n.incline_approach_equilibrium.ready = n.incline_approach_equilibrium.frozen = True
            n.incline_approach_equilibrium.axis = (0., 0., 1.)
            n.incline_approach_yaw = 0.
            n.incline_approach_reference = 2.
            n.incline_approach_base = n.incline_approach_takeover = .49
            return n

        def feedback(self, n, front=.4, top=.5):
            now = rospy.Time.now()
            q = n.incline.q or pose(0)
            n.odom = Odometry(); n.odom.header.stamp = now
            n.odom.pose.pose.orientation = Quaternion(*q)
            n.odom.pose.pose.position.z = 2.
            n.odom_received_at = now
            n.front_range = Range(range=front, min_range=.03, max_range=40.); n.front_range.header.stamp = now
            n.front_received_at = now; n.front_filtered_m = front
            n.top_range = Range(range=top, min_range=.03, max_range=40.); n.top_range.header.stamp = now
            n.top_received_at = now; n.top_filtered_m = top
            n.sensor_health = SensorHealth(front_valid=True, ceiling_valid=True)
            n.sensor_health.header.stamp = now; n.sensor_health_received_at = now
            n.horizontal_velocity_ready = True
            n.horizontal_measured = (0., 0.)
            n.flight_state = State(connected=True, armed=True, mode='OFFBOARD'); n.flight_state.header.stamp = now
            n.flight_state_received_at = now
            n.manager_phase = 'ACTIVE'; n.manager_phase_received_at = now
            output = AttitudeTarget(); output.header.stamp = now
            output.orientation = Quaternion(*q)
            output.thrust = n.incline.thrust if math.isfinite(n.incline.thrust) else .49
            n._valid_wall_output = mock.Mock(return_value=output)
            n.incline_approach_source = (output, now)
            n.operator_received_at = now

        def warm_still_pitch(self, n):
            for _ in range(30):
                self.clock += .02
                self.feedback(n, front=.18, top=.257)
                n.odom.pose.pose.orientation = Quaternion(*pose(0))
                n._valid_wall_output.return_value.orientation = Quaternion(*pose(9))
                n._control_cycle_at(rospy.Time.now())
                if n.incline.phase != 'SLOW_FLIP':
                    break
            self.assertEqual(n.incline.phase, 'CONTACT_SETTLE')

        def test_adapter_waits_for_front_gate_and_far_safety_then_emits_candidate(self):
            n = self.node()
            for _ in range(25):
                self.clock += .02
                self.feedback(n, front=1.801)
                n._control_cycle_at(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'WAIT')
            for _ in range(23):
                self.clock += .02
                self.feedback(n, front=1.80)
                n._control_cycle_at(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'APPROACH')
            candidate = n.control_candidate_publisher.publish.call_args[0][0]
            self.assertTrue(candidate.incline_active)
            self.assertEqual(candidate.source, C.SOURCE_WALL)
            self.assertTrue(candidate.acquire_request and candidate.phase_valid and candidate.valid)
            self.clock += .02; self.feedback(n, front=.1)
            n._control_cycle_at(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'SLOW_FLIP')
            self.warm_still_pitch(n)
            self.clock += .02; self.feedback(n, top=.055)
            n.odom.pose.pose.orientation = Quaternion(*pose(0))
            n._control_cycle_at(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'HOLD')

        def test_incline_flip_consumes_live_top_callback_without_wall_progress(self):
            n = self.node(); self.feedback(n, front=.18, top=.257)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'SLOW_FLIP')
            self.assertEqual(n.state, W.STATE_FLIP_TO_WALL)
            self.assertEqual(n.flip_elapsed_s, 0.)
            self.assertIsNone(n.top_hold_accept_after)
            n._late_top_window_open = mock.Mock(side_effect=AssertionError('side-wall gate used'))
            self.warm_still_pitch(n)
            for distance, phase in ((.192, 'CONTACT_SETTLE'), (.071, 'CONTACT_SETTLE'),
                                    (.070, 'CONTACT_SETTLE'), (.069, 'HOLD')):
                self.clock += .1
                self.feedback(n, top=n.top_range.range)
                n.odom.pose.pose.orientation = Quaternion(*pose(0))
                msg = Range(range=distance, min_range=.03, max_range=40.)
                msg.header.stamp = rospy.Time.now()
                before_q, before_thrust = n.incline.q, n.incline.thrust
                n._on_top_range(msg)
                self.assertEqual(n.top_range, msg)
                self.assertTrue(n._top_fresh(rospy.Time.now()))
                n._incline_cycle(rospy.Time.now())
                self.assertEqual(n.incline.phase, phase)
                if phase == 'HOLD':
                    self.assertEqual(n.incline.q, pose(0))
                    self.assertEqual(n.incline.thrust, before_thrust)
            n._late_top_window_open.assert_not_called()

        def test_side_wall_flip_keeps_late_top_callback_gate(self):
            n = self.node(); self.feedback(n, top=.257)
            n.incline_selected = False
            n.state = W.STATE_FLIP_TO_WALL
            n._late_top_window_open = mock.Mock(return_value=False)
            self.clock += .1
            msg = Range(range=.064, min_range=.03, max_range=40.)
            msg.header.stamp = rospy.Time.now()
            old_range, old_received = n.top_range, n.top_received_at
            n._on_top_range(msg)
            self.assertIs(n.top_range, old_range)
            self.assertEqual(n.top_received_at, old_received)
            n._late_top_window_open.assert_called_once()
            n._late_top_window_open.return_value = True
            n._on_top_range(msg)
            self.assertEqual(n.top_range, msg)

        def test_incline_flip_still_rejects_invalid_and_replayed_top_frames(self):
            n = self.node(); self.feedback(n, top=.257)
            n.state = W.STATE_FLIP_TO_WALL
            self.clock += .1
            first = Range(range=.2, min_range=.03, max_range=40.)
            first.header.stamp = rospy.Time.now()
            n._on_top_range(first)
            for value in (math.nan, math.inf, .02):
                self.clock += .02
                bad = Range(range=value, min_range=.03, max_range=40.)
                bad.header.stamp = rospy.Time.now()
                n._on_top_range(bad)
                self.assertIs(n.top_range, first)
            replay = Range(range=.064, min_range=.03, max_range=40.)
            replay.header.stamp = first.header.stamp
            n._on_top_range(replay)
            self.assertIs(n.top_range, first)

        def test_active_profile_is_latched_until_exit(self):
            n = self.node()
            n.state = W.STATE_WALL_HOLD
            n._on_operator(O(mode=O.MODE_WALL, enable_control=True))
            self.assertTrue(n.incline_selected)
            self.assertFalse(n._incline_requested(rospy.Time.now()))

        def test_mavros_source_lead_matches_wall_feedback_gate(self):
            n = self.node()
            for lead in (0., .029155, .099, .101, .2):
                with self.subTest(lead=lead):
                    self.feedback(n)
                    n.odom.header.stamp = rospy.Time.from_sec(self.clock + lead)
                    n.flight_state.header.stamp = rospy.Time.from_sec(self.clock + lead)
                    f = n._incline_feedback_at(rospy.Time.now())
                    self.assertEqual(f.pose_valid, n._odom_fresh(rospy.Time.now()))
                    self.assertEqual(f.pose_valid, lead < .1)
                    self.assertEqual(f.control_valid, lead < .1)

        def test_recorded_29ms_source_lead_does_not_abort_approach(self):
            n = self.node(); self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            self.clock += .04
            self.feedback(n)
            n.odom.header.stamp = rospy.Time.from_sec(self.clock + .029155)
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'APPROACH')
            self.assertTrue(n.control_candidate_publisher.publish.call_args[0][0].valid)

        def test_source_tolerance_keeps_receipt_and_source_timeout_checks(self):
            n = self.node()
            for invalid in ('odom_receipt', 'odom_source', 'flight_receipt', 'flight_source', 'zero_source'):
                with self.subTest(invalid=invalid):
                    self.feedback(n)
                    if invalid == 'odom_receipt':
                        n.odom_received_at = rospy.Time.from_sec(self.clock - n.odom_timeout_s - .01)
                    elif invalid == 'odom_source':
                        n.odom.header.stamp = rospy.Time.from_sec(self.clock - n.odom_timeout_s - .01)
                    elif invalid == 'flight_receipt':
                        n.flight_state_received_at = rospy.Time.from_sec(self.clock - n.state_timeout_s - .01)
                    elif invalid == 'flight_source':
                        n.flight_state.header.stamp = rospy.Time.from_sec(self.clock - n.state_timeout_s - .01)
                    else:
                        n.odom.header.stamp = n.flight_state.header.stamp = rospy.Time()
                    f = n._incline_feedback_at(rospy.Time.now())
                    if invalid.startswith('odom') or invalid == 'zero_source':
                        self.assertFalse(f.pose_valid)
                    if invalid.startswith('flight') or invalid == 'zero_source':
                        self.assertFalse(f.control_valid)

        def test_excessive_source_lead_still_requests_landing(self):
            n = self.node(); self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            self.clock += .02; self.feedback(n)
            n.odom.header.stamp = rospy.Time.from_sec(self.clock + .101)
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'LAND')
            self.assertTrue(n.abort_land_requested)

        def test_external_mode_change_with_bounded_source_lead_releases_task(self):
            n = self.node(); self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            self.clock += .02; self.feedback(n)
            n.flight_state.mode = 'POSCTL'
            n.flight_state.header.stamp = rospy.Time.from_sec(self.clock + .029155)
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'ABORT_DONE')

        def test_incline_height_is_strictly_above_10cm_and_wall_stays_30cm(self):
            n = self.node()
            self.assertEqual(n.min_altitude_m, .30)
            for height, expected in ((None, False), (math.nan, False), (.099, False), (.10, False), (.101, True)):
                n._entry_height = lambda: height
                self.assertEqual(n._incline_entry_height_ready(), expected)
            self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            status = n._incline_status(rospy.Time.now(), f, True)
            self.assertAlmostEqual(status.min_entry_height_m, .10)

        def test_flip_failure_publishes_abort_land_request(self):
            n = self.node(); self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            n.incline.phase = 'SLOW_FLIP'
            n.incline.abort(f, 'flip failed')
            n._incline_cycle(rospy.Time.now())
            status = n._incline_status(rospy.Time.now(), f, True)
            self.assertEqual(status.state, W.STATE_ABORT)
            self.assertTrue(status.abort_land_requested)
            self.assertTrue(status.incline_active)

        def test_manager_requests_auto_land_for_incline_abort(self):
            m = Manager.__new__(Manager)
            m.phase = 'ACTIVE'; m.selected_mode = O.MODE_WALL
            m.wall = W(state=W.STATE_ABORT, incline_active=True, abort_land_requested=True,
                       detach_range_maneuver_id='incline-failure', detach_range_episode=1)
            m.wall.header.stamp = rospy.Time.now(); m.wall_at = rospy.Time.now()
            m.status_timeout_s = .5; m.state_timeout_s = 1.5
            m.flight = State(connected=True, armed=True, mode='OFFBOARD')
            m.flight.header.stamp = rospy.Time.now(); m.flight_at = rospy.Time.now()
            m.kill_guard_enabled = False
            m._set_phase = lambda phase, reason: (setattr(m, 'phase', phase), setattr(m, 'phase_reason', reason))
            m._request_mode = mock.Mock()
            m.prestream_pub = mock.Mock(); m.phase_pub = mock.Mock(); m.phase_reason_pub = mock.Mock()
            self.assertTrue(m._tick_wall_abort_land(rospy.Time.now()))
            self.assertEqual(m.phase, 'WALL_LANDING')
            m._request_mode.assert_called_once_with('AUTO.LAND')

        def test_detach_does_not_start_side_wall_range_task(self):
            n = self.node()
            n.state = W.STATE_WALL_HOLD
            n.incline.phase = 'HOLD'
            n.detach_range_enabled = True
            old = n.detach_task_phase
            self.feedback(n)  # Detach now requires a fresh measured yaw at receipt.
            n._on_detach(Bool(data=True))
            self.assertTrue(n.detach_requested)
            self.assertEqual(n.detach_task_phase, old)

        def test_abort_handoff_waits_for_fresh_disarm_and_requires_release(self):
            node = self.node()
            self.feedback(node)
            now = rospy.Time.now()
            feedback = node._incline_feedback_at(now)
            self.assertTrue(node.incline.start(feedback, pose(0), .49))
            node.incline.abort(feedback, 'contact attitude fault')
            node._incline_cycle(now)

            self.clock += .02
            self.feedback(node)
            node.flight_state.mode = 'AUTO.LAND'
            node._incline_cycle(rospy.Time.now())
            self.assertEqual(node.state, W.STATE_ABORT)
            self.assertFalse(node.abort_land_requested)
            self.assertFalse(node.control_candidate_publisher.publish.call_args.args[0].keep_ownership)

            self.clock += .02
            self.feedback(node)
            node.flight_state.armed = False
            node.flight_state.header.stamp = now
            node._incline_cycle(rospy.Time.now())
            self.assertEqual(node.state, W.STATE_ABORT)

            node.flight_state.header.stamp = rospy.Time.now()
            node._incline_cycle(rospy.Time.now())
            self.assertEqual(node.state, W.STATE_IDLE)
            self.assertEqual(node.incline.phase, 'ABORT_DONE')
            self.assertEqual(node.incline.fault, 'contact attitude fault')

            node._on_operator(O(mode=O.MODE_INCLINE, enable_control=True))
            node._incline_cycle(rospy.Time.now())
            self.assertEqual(node.incline.phase, 'ABORT_DONE')
            status = node._incline_status(rospy.Time.now(), node.incline_feedback, False)
            self.assertFalse(status.incline_ready)

            node._on_operator(O(mode=O.MODE_STANDBY, enable_control=False))
            node._on_operator(O(mode=O.MODE_INCLINE, enable_control=True))
            self.assertEqual(node.incline.phase, 'WAIT')
            self.assertTrue(node.incline_selected)

        def test_external_mode_change_releases_without_reentering(self):
            n = self.node(); self.feedback(n)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            n.flight_state.mode = 'POSCTL'
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'ABORT_DONE')
            n.flight_state.mode = 'OFFBOARD'
            n._incline_cycle(rospy.Time.now())
            self.assertEqual(n.incline.phase, 'ABORT_DONE')
            self.assertFalse(n.control_candidate_publisher.publish.call_args[0][0].keep_ownership)

        def test_terminal_start_detach_and_posctl_release(self):
            with mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                n = Terminal()
            n._on_state(State(connected=True, armed=True, mode='POSCTL'))
            n._on_command(String(data=json.dumps({'id': 'incline-1', 'command': 'incline'})))
            self.assertEqual(n.mode, O.MODE_INCLINE)
            self.assertTrue(json.loads(n.command_ack_pub.publish.call_args[0][0].data)['accepted'])
            n._apply_command(String(data='detach')); n._on_timer(None)
            n.wall_detach_pub.publish.assert_called_with(Bool(data=True))
            n._on_state(State(connected=True, armed=True, mode='OFFBOARD'))
            n._on_state(State(connected=True, armed=True, mode='POSCTL'))
            self.assertEqual(n.mode, O.MODE_STANDBY)

        def test_terminal_rejects_unconfigured_incline(self):
            self.params['/incline_attachment/flip_thrust_max'] = 0.
            with mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                n = Terminal()
            n._on_state(State(connected=True, armed=True, mode='POSCTL'))
            n._apply_command(String(data='incline'))
            self.assertEqual(n.mode, O.MODE_STANDBY)

        def test_plain_terminal_incline_rejects_stale_flight_state(self):
            with mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                n = Terminal()
            n._on_state(State(connected=True, armed=True, mode='POSCTL'))
            self.clock += 2.
            n._apply_command(String(data='incline'))
            self.assertEqual(n.mode, O.MODE_STANDBY)

        def test_manager_shares_owner_but_keeps_distance_and_profile_gate(self):
            m = Manager.__new__(Manager)
            m.operator = O(mode=O.MODE_INCLINE, enable_control=True)
            m.operator_at = rospy.Time.now(); m.operator_timeout_s = .5
            m.wall = W(incline_active=True, incline_ready=True, state=W.STATE_IDLE,
                front_ready=True, front_range_fresh=True, top_range_fresh=True,
                horizontal_equilibrium_valid=True, entry_height_ready=True)
            m.wall.header.stamp = rospy.Time.now(); m.wall_at = rospy.Time.now(); m.status_timeout_s = .5
            self.assertEqual(m._requested_mode(rospy.Time.now()), O.MODE_WALL)
            self.assertEqual(m._pilot_mode(), 'POSCTL')
            self.assertTrue(m._wall_takeover_ready(rospy.Time.now()))
            m.wall.front_ready = False
            self.assertFalse(m._wall_takeover_ready(rospy.Time.now()))
            m.wall.front_ready = True; m.wall.incline_active = False
            self.assertFalse(m._wall_takeover_ready(rospy.Time.now()))

        def test_output_envelope_has_no_instant_abort_level_bypass(self):
            m = OutputMux.__new__(OutputMux)
            m.max_thrust = .85; m.min_thrust = .1
            m.incline_output_settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            m._wall_publication_seed = lambda now: (pose(60), .65, rospy.Time.from_sec(self.clock-.02), C.SOURCE_WALL)
            target = AttitudeTarget(orientation=Quaternion(*pose(0)), thrust=.49)
            candidate = C(incline_active=True, control_phase=W.STATE_ABORT)
            result = m._limit_wall_publication(rospy.Time.now(), target, candidate)
            q = tuple(getattr(result.orientation, key) for key in 'xyzw')
            self.assertLessEqual(quaternion_angle(pose(60), q), math.radians(.6)+1e-8)
            self.assertLessEqual(abs(result.thrust-.65), .004+1e-8)

        def test_candidate_cannot_masquerade_as_other_wall_profile(self):
            m = OutputMux.__new__(OutputMux); m.max_thrust=.85
            m.operator = O(mode=O.MODE_INCLINE, enable_control=True)
            candidate = C(acquire_request=True, incline_active=False)
            self.assertEqual(m._wall_candidate_problem(candidate, rospy.Time.now()), 'incline_profile_acquisition_mismatch')

        def test_flip_publication_allows_support_slew_but_remains_continuous(self):
            m = OutputMux.__new__(OutputMux)
            m.max_thrust = .85; m.min_thrust = .1
            m.incline_output_settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            m._wall_publication_seed = lambda now: (pose(0), .49, rospy.Time.from_sec(self.clock-.02), C.SOURCE_WALL)
            candidate = C(incline_active=True, control_phase=W.STATE_FLIP_TO_WALL)
            result = m._limit_wall_publication(rospy.Time.now(),
                AttitudeTarget(orientation=Quaternion(*pose(10)), thrust=.57), candidate)
            self.assertAlmostEqual(result.thrust, .494)
            q = tuple(getattr(result.orientation,k) for k in 'xyzw')
            self.assertLessEqual(quaternion_angle(pose(0), q), math.radians(.2)+1e-8)
            # Repeating the call cannot accumulate against the same sent seed.
            again = m._limit_wall_publication(rospy.Time.now(),
                AttitudeTarget(orientation=Quaternion(*pose(10)), thrust=.57), candidate)
            self.assertAlmostEqual(again.thrust, .494)

        def test_flip_support_does_not_relax_hold_or_return_output_limits(self):
            m = OutputMux.__new__(OutputMux)
            m.max_thrust = .85; m.min_thrust = .1
            m.incline_output_settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            m._wall_publication_seed = lambda now: (pose(0), .49, rospy.Time.from_sec(self.clock-.02), C.SOURCE_WALL)
            for phase, expected in ((W.STATE_WALL_HOLD, .4906),
                                    (W.STATE_DETACH_ROTATE, .494)):
                result = m._limit_wall_publication(rospy.Time.now(),
                    AttitudeTarget(orientation=Quaternion(*pose(0)), thrust=.57),
                    C(incline_active=True, control_phase=phase))
                self.assertAlmostEqual(result.thrust, expected)

        def test_flip_status_records_support_reference_correction_and_targets(self):
            n = self.node(); self.feedback(n, front=.18)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            n._incline_cycle(rospy.Time.now())
            self.clock += .02; self.feedback(n, front=.18)
            n.odom.pose.pose.position.z = 1.95
            n.odom.twist.twist.linear.z = -.4
            n._incline_cycle(rospy.Time.now())
            status = n._incline_status(rospy.Time.now(), n.incline_feedback, True)
            self.assertTrue(status.flip_vertical_support_enabled)
            self.assertEqual(status.vertical_reference_m, 2.)
            self.assertAlmostEqual(status.vertical_thrust_correction, .08, places=6)
            self.assertAlmostEqual(status.flip_support_thrust, .57, places=6)
            self.assertAlmostEqual(status.thrust_normalized, .494, places=6)

        def test_front_trigger_boost_reaches_final_output_with_attitude_continuity(self):
            n = self.node(); self.feedback(n, front=.18)
            f = n._incline_feedback_at(rospy.Time.now())
            self.assertTrue(n.incline.start(f, pose(0), .49))
            n._incline_cycle(rospy.Time.now())
            m = OutputMux.__new__(OutputMux)
            m.max_thrust = .85; m.min_thrust = .1
            m.incline_output_settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            sent = [pose(0), .49, rospy.Time.now(), C.SOURCE_WALL]
            m._wall_publication_seed = lambda now: tuple(sent)
            for _ in range(20):
                self.clock += .02; self.feedback(n, front=.18)
                actual = AttitudeTarget(orientation=Quaternion(*sent[0]), thrust=sent[1])
                actual.header.stamp = sent[2]
                n._valid_wall_output = mock.Mock(return_value=actual)
                n._incline_cycle(rospy.Time.now())
                candidate = n.control_candidate_publisher.publish.call_args[0][0]
                self.assertTrue(candidate.valid and candidate.incline_active)
                target = AttitudeTarget(orientation=Quaternion(*n.incline.q), thrust=n.incline.thrust)
                result = m._limit_wall_publication(rospy.Time.now(), target, candidate)
                self.assertIsNotNone(result)
                q = tuple(getattr(result.orientation,k) for k in 'xyzw')
                self.assertLessEqual(quaternion_angle(sent[0],q), math.radians(.2)+1e-8)
                self.assertLessEqual(abs(result.thrust-sent[1]), .004+1e-8)
                sent[:] = [q, result.thrust, rospy.Time.now(), C.SOURCE_WALL]
            self.assertEqual(n.incline.phase, 'SLOW_FLIP')
            self.assertGreater(quaternion_angle(pose(0),sent[0]), 0.)
            # Actual pitch has begun, so tilt feedforward adds a small amount.
            self.assertGreaterEqual(sent[1], .53-1e-6)
            self.assertLess(sent[1], .531)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_return_parity_cases():
    """Regression coverage for incline return and captured wall handover parity."""
    from dataclasses import replace
    import math
    import unittest

    fixtures = _incline_attachment_cases()
    pose = fixtures.pose
    from px4_wall_ceiling_control.domain.geometry import quaternion_angle


    class Planner:
        def __init__(self, angle, proposed, done=False):
            self.angle = math.radians(angle)
            self.rate, self.accel = .12, .23
            self.proposed = math.radians(proposed)
            self.max_rate = math.radians(30)
            self.max_angle = math.radians(65)
            self.segment = object()
            self.done = done

        def step(self, dt, goal):
            self.angle = self.proposed
            self.rate, self.accel = .34, .45
            return self.angle


    class InclineReturnParityTests(unittest.TestCase):
        def setUp(self):
            fixture = fixtures.InclineLogicTests()
            fixture.setUp()
            self.c, self.f = fixture.c, fixture.f
            self.f = replace(self.f, q=pose(30), applied_q=pose(30), top_valid=False)
            self.c.phase = 'HOLD'
            self.c._return(self.f)

        def step(self, **changes):
            now = self.f.now+.02
            values = dict(now=now, pose_stamp=now, output_stamp=now)
            values.update(changes)
            self.f = replace(self.f, **values)
            self.c.step(self.f)

        def test_limit_11_is_valid_but_above_return_envelope_rejected(self):
            self.assertEqual(self.c.s.detach_max_tracking_error_deg, 11.)
            self.assertFalse(self.c.s.error(.85))
            self.assertTrue(replace(self.c.s, detach_max_tracking_error_deg=11.01).error(.85))
            self.assertEqual(self.c.s.flip_max_tracking_error_deg, 10.)

        def test_error_reducing_step_allowed_while_already_over_limit(self):
            self.c.planner = Planner(30, 29)
            self.step(q=pose(-15))
            self.assertFalse(self.c.return_tracking_limited)
            self.assertLess(quaternion_angle(self.c.q, self.f.q), math.radians(45))
            self.assertGreater(quaternion_angle(self.c.q, self.f.q), math.radians(30))

        def test_error_increasing_step_over_limit_restores_kinematics(self):
            self.c.planner = Planner(30, 31)
            old = self.c.q
            self.step(q=pose(0))
            self.assertTrue(self.c.return_tracking_limited)
            self.assertEqual(self.c.q, old)
            self.assertAlmostEqual(self.c.planner.angle, math.radians(30))
            self.assertEqual((self.c.planner.rate, self.c.planner.accel), (.12, .23))
            self.assertIsNone(self.c.planner.segment)
            self.assertFalse(self.c.planner.done)

        def test_error_increasing_step_inside_limit_is_allowed(self):
            self.c.planner = Planner(30, 31)
            self.step(q=pose(25))
            self.assertFalse(self.c.return_tracking_limited)
            self.assertGreater(self.c.axis.angle(self.c.q), math.radians(30))

        def test_increasing_motion_at_11_allowed_but_above_11_blocked(self):
            for proposed, blocked in ((11., False), (11.01, True)):
                with self.subTest(proposed=proposed):
                    self.setUp()
                    self.c.q = pose(10)
                    self.c.planner = Planner(10, proposed)
                    self.step(q=pose(0))
                    self.assertEqual(self.c.return_tracking_limited, blocked)

        def finish(self, pitch=8, rate=30):
            self.c.planner = Planner(30, 0, done=True)
            self.step(q=pose(pitch), body_rate=(0., math.radians(rate), 0.))

        def test_recover_entry_below_10_without_rate_or_dwell_gate(self):
            self.finish()
            self.assertEqual(self.c.phase, 'RECOVER')
            self.assertFalse(self.c.recover_stable)

        def test_recover_entry_excludes_10_and_requires_finished_trajectory(self):
            self.finish(pitch=10)
            self.assertEqual(self.c.phase, 'RETURN')
            self.c.planner.done = False
            self.step(q=pose(8))
            self.assertEqual(self.c.phase, 'RETURN')

        def test_negative_pitch_after_completion_requests_land_like_wall(self):
            self.finish(pitch=-1)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('负', self.c.reason)

        def test_handover_uses_attitude_dwell_not_height_speed_and_stays_ready(self):
            self.finish()
            for _ in range(27):
                self.step(q=pose(8), body_rate=(0., math.radians(15), 0.),
                          height=5., vz=1., horizontal_speed=2.)
            self.assertEqual(self.c.phase, 'EXIT')
            self.assertTrue(self.c.recover_stable)
            self.step(q=pose(8))
            self.assertEqual(self.c.phase, 'EXIT')
            self.assertTrue(self.c.recover_stable)
            self.step(body_rate=(0., math.radians(21), 0.))
            self.assertEqual(self.c.phase, 'RECOVER')
            self.assertFalse(self.c.recover_stable)

        def test_repeated_pose_samples_cannot_complete_handover(self):
            self.finish()
            frozen = self.f.pose_stamp
            for _ in range(40):
                self.step(q=pose(8), body_rate=(0., 0., 0.), pose_stamp=frozen)
            self.assertEqual(self.c.phase, 'RECOVER')
            self.assertFalse(self.c.recover_stable)


    class InclineCapturedHandoverTests(unittest.TestCase):
        def setUp(self):
            boundary = _incline_integration_cases()
            self.boundary = boundary
            self.fixture = boundary.InclineBoundaryTests()
            self.fixture.setUp()
            self.addCleanup(self.fixture.doCleanups)
            self.n = self.fixture.node()
            self.fixture.feedback(self.n)
            now = boundary.rospy.Time.now()
            f = self.n._incline_feedback_at(now)
            self.assertTrue(self.n.incline.start(f, pose(0), .49))
            self.n.incline.phase = 'EXIT'
            self.n.incline.recover_stable = True
            self.n.state = boundary.W.STATE_EXIT
            self.status = self.n._incline_status(now, f, True)

        def test_adapter_and_candidate_select_captured_handover(self):
            self.assertTrue(self.status.recover_attitude_locked)
            self.assertTrue(self.status.recover_stable)
            self.assertTrue(self.status.detach_completed and self.status.recovery_completed)
            c = self.n._build_control_candidate(self.status, 'incline-test', 1)
            self.assertTrue(c.recover_attitude_locked and c.incline_active)

        def test_shared_manager_still_requires_fcu_and_fusion_and_live_stability(self):
            b = self.boundary
            m = b.Manager.__new__(b.Manager)
            now = b.rospy.Time.now()
            m.wall, m.wall_at = self.status, now
            m.status_timeout_s = m.output_timeout_s = m.odom_timeout_s = .5
            m.selected_mode = b.O.MODE_WALL
            m.output_mode, m.output_at = 2, now
            m.odom, m.odom_at = self.n.odom, now
            m.odom_twist_in_child_frame = True
            m._range_px4_rc_failure = b.mock.Mock(return_value='')
            m._wall_fusion_handover_ready = b.mock.Mock(return_value=True)
            self.assertTrue(m._handover_ready(now))
            m._range_px4_rc_failure.return_value = 'FCU estimator not ready'
            self.assertFalse(m._handover_ready(now))
            m._range_px4_rc_failure.return_value = ''
            m._wall_fusion_handover_ready.return_value = False
            self.assertFalse(m._handover_ready(now))
            m._wall_fusion_handover_ready.return_value = True
            m.wall.recover_stable = False
            self.assertFalse(m._handover_ready(now))
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _incline_return_support_cases():
    """HOLD-seeded return support with hover floor and bounded collective fall."""
    from dataclasses import replace
    import math
    import unittest

    fixtures = _incline_attachment_cases()
    from px4_wall_ceiling_control.domain.departure_height import DepartureHeightController
    from px4_wall_ceiling_control.domain.incline_return_support import InclineReturnSupport


    class ReturnSupportTests(unittest.TestCase):
        def setUp(self):
            self.now = 10.
            self.height = DepartureHeightController(max_thrust=.85, thrust_slew=.2)
            self.height.begin(4.23, .50, .588, self.now)
            self.c = InclineReturnSupport(self.height, .588, math.cos(math.radians(30)), .20, .05)

        def tick(self, **changes):
            self.now += .02
            data = dict(now=self.now, height=4.23, vz=0.,
                        vertical_fraction=math.cos(math.radians(30)),
                        actual_thrust=self.c.value, height_kp=.30, velocity_kp=.30)
            data.update(changes)
            return self.c.update(**data)

        def test_entry_command_is_exact_final_hold_collective(self):
            self.assertEqual(self.c.value, .588)
            self.assertEqual(self.c.hover_floor, .5)
            self.assertAlmostEqual(self.c.vertical_base, .588*math.cos(math.radians(30)))

        def test_recorded_ascent_feedback_cannot_cancel_tilt_support(self):
            for z, vz in ((4.44, 1.05), (4.61, 1.03), (4.69, .94), (4.59, .70), (4.32, .63)):
                previous = self.c.value
                output = self.tick(height=z, vz=vz)
                self.assertGreaterEqual(output, .5/math.cos(math.radians(30))-1e-9)
                self.assertLessEqual(previous-output, .001+1e-9)
            self.assertAlmostEqual(self.c.requested, .5/math.cos(math.radians(30)))

        def test_collective_can_decrease_as_attitude_levels_but_never_below_hover(self):
            values = []
            for i in range(151):
                angle = math.radians(30.*(1.-i/150.))
                previous = self.c.value
                output = self.tick(height=5., vz=1., vertical_fraction=math.cos(angle))
                self.assertGreaterEqual(output, .5)
                self.assertLessEqual(previous-output, .001+1e-9)
                values.append(output)
            self.assertLess(values[-1], values[0])
            self.assertAlmostEqual(values[-1], .5)

        def test_no_extra_level_confirmation_or_timed_release_stage(self):
            previous = self.c.value
            output = self.tick(vertical_fraction=1.)
            self.assertLess(output, previous)
            self.assertGreaterEqual(output, .5)

        def test_descent_can_add_support_with_cap_and_rise_slew(self):
            for _ in range(100):
                previous = self.c.value
                output = self.tick(height=3.8, vz=-1.)
                self.assertGreaterEqual(output, previous)
                self.assertLessEqual(output-previous, .004+1e-9)
                self.assertLessEqual(output, .85)
            self.assertGreater(self.c.value, .588)

        def test_delayed_actual_echo_cannot_reset_the_bounded_command_ramp(self):
            values = [self.tick(height=5., vz=1., vertical_fraction=1., actual_thrust=.588)
                      for _ in range(100)]
            self.assertTrue(all(0. <= a-b <= .001+1e-9 for a, b in zip(values, values[1:])))
            self.assertAlmostEqual(values[-1], .5)

        def test_callback_stall_does_not_cause_a_catchup_thrust_drop(self):
            self.now += 2.
            previous = self.c.value
            output = self.tick(height=5., vz=1., vertical_fraction=1.)
            self.assertLessEqual(previous-output, .05*.05+1e-9)

        def test_tilt_compensation_saturates_inside_collective_cap(self):
            for _ in range(100):
                self.tick(vertical_fraction=.4, vz=-1.)
            self.assertLessEqual(self.c.value, .85)
            self.assertTrue(self.c.saturated)


    class ReturnSupportStateTests(unittest.TestCase):
        def setUp(self):
            self.fixture = fixtures.InclineLogicTests()
            self.fixture.setUp()
            self.fixture.contact(30)
            self.c = self.fixture.c
            self.c.step(self.fixture.f, detach=True)

        def tick(self, **changes):
            self.fixture.tick(**changes)

        def test_initial_return_keeps_last_actual_hold_collective(self):
            self.assertEqual(self.c.phase, 'RETURN')
            self.assertEqual(self.c.thrust, self.fixture.f.applied_thrust)
            for _ in range(25):
                previous = self.c.thrust
                self.tick(q=fixtures.pose(30), applied_q=fixtures.pose(30), height=5., vz=1.)
                self.assertGreaterEqual(self.c.thrust, self.c.base)
                self.assertLessEqual(previous-self.c.thrust, .001+1e-9)

        def test_recovery_does_not_acquire_a_new_5_degree_or_release_wait(self):
            self.c.phase = 'RECOVER'
            self.c.recovery_started = self.fixture.f.now
            self.c.q = self.c.hover
            for _ in range(30):
                self.tick(q=fixtures.pose(8), applied_q=fixtures.pose(0),
                          body_rate=(0., math.radians(15), 0.))
            self.assertEqual(self.c.phase, 'EXIT')
            self.assertTrue(self.c.recover_stable)
            self.assertGreaterEqual(self.c.thrust, self.c.base)

        def test_actual_recovery_entry_recaptures_height_without_commanding_descent(self):
            Planner = _incline_return_parity_cases().Planner
            self.c.planner = Planner(30, 0, done=True)
            self.tick(q=fixtures.pose(8), height=5.)
            self.assertEqual(self.c.phase, 'RECOVER')
            self.assertEqual(self.c.reference_height, 5.)
            self.assertEqual(self.c.support.reference, 5.)
            self.assertEqual(self.c.support.target_speed, 0.)
            self.assertGreaterEqual(self.c.thrust, self.c.base)

        def test_invalid_entry_below_hover_floor_aborts_instead_of_jumping_collective(self):
            self.fixture.setUp()
            self.c = self.fixture.c
            self.c.phase = 'HOLD'
            self.fixture.f = replace(self.fixture.f, applied_thrust=self.c.base-.02)
            self.c._return(self.fixture.f)
            self.assertEqual(self.c.phase, 'LAND')
            self.assertIn('悬停基准', self.c.fault)

        def test_drop_slew_cannot_exceed_return_rise_envelope(self):
            self.assertTrue(replace(self.c.s, return_thrust_drop_slew_per_s=.21).error(.85))


    class ReturnFinalPublicationTests(unittest.TestCase):
        def test_normal_return_fall_is_slow_but_abort_envelope_is_preserved(self):
            boundary = _incline_integration_cases()
            from px4_wall_ceiling_control.domain.incline_attachment import InclineSettings
            m = boundary.OutputMux.__new__(boundary.OutputMux)
            m.max_thrust, m.min_thrust = .85, .1
            m.incline_output_settings = InclineSettings(enabled=True, flip_thrust_max=.75)
            now = boundary.rospy.Time.from_sec(10.)
            m._wall_publication_seed = lambda unused: (
                fixtures.pose(0), .588, boundary.rospy.Time.from_sec(9.98), boundary.C.SOURCE_WALL)
            for phase, expected in ((boundary.W.STATE_DETACH_ROTATE, .587),
                                    (boundary.W.STATE_RECOVER, .587),
                                    (boundary.W.STATE_EXIT, .587),
                                    (boundary.W.STATE_ABORT, .584)):
                target = boundary.AttitudeTarget(orientation=boundary.Quaternion(*fixtures.pose(0)), thrust=.2)
                result = m._limit_incline_publication(now, target,
                    boundary.C(incline_active=True, control_phase=phase))
                self.assertAlmostEqual(result.thrust, expected, places=6)
    return SimpleNamespace(**locals())

globals().update(
    _test_classes(
        _incline_approach_parity_cases,
        _incline_attachment_cases,
        _incline_console_cases,
        _incline_detach_yaw_cases,
        _incline_integration_cases,
        _incline_return_parity_cases,
        _incline_return_support_cases,
    )
)

if __name__ == "__main__":
    unittest.main()
