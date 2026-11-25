"""Fused ENU height owns normal ceiling descent; pressure is diagnostic only."""
import unittest
import rospy
from mavros_msgs.msg import EstimatorStatus
from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, CeilingRcAssist
import test_ceiling_motion as motion
import test_ceiling_ch12_handover as consent


class FusedHeightTests(unittest.TestCase):
    def setUp(self):
        self.fx=motion.CeilingMotionLifecycleTests()
        self.fx.extra_params={'~detach_fused_height_enabled':True}
        self.fx.setUp();self.addCleanup(self.fx.doCleanups)
        self.n=self.fx.n;self.fx.hold()
        self.assertEqual(self.n.hold_fused_height_m,2.)
        self.n.detach_requested=True
        self.fx.feed(distance=.6)
        self.assertEqual(self.n.state,S.STATE_DETACH)

    def descend(self, **kw):
        for drop in (.1,.2,.3,.4,.51):status=self.fx.feed(distance=.6,drop=drop,vz=-.15,**kw)
        return status

    def test_pressure_descent_cannot_complete_unchanged_fused_height(self):
        for _ in range(5):status=self.fx.feed(distance=.6,pressure_drop=.8)
        self.assertEqual(self.n.state,S.STATE_DETACH)
        self.assertFalse(status.detach_height_ready)
        self.assertAlmostEqual(status.descended_height_m,0.)
        self.assertAlmostEqual(status.baro_descended_height_m,.8,places=3)
        self.assertEqual(status.height_source,'px4_fused_hold_relative')

    def test_fused_descent_and_recovery_do_not_require_pressure(self):
        self.n.baro_received_at=None
        status=self.descend(baro=False)
        self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
        self.assertTrue(status.detach_height_ready)
        self.assertAlmostEqual(status.descended_height_m,.51,places=4)
        for _ in range(9):status=self.fx.feed(distance=.6,drop=.51,baro=False)
        self.assertTrue(status.recovery_ready)
        self.assertTrue(status.recovery_attitude_locked)
        self.assertTrue(status.height_feedback_valid)
        self.assertFalse(status.baro_fresh)
        self.assertAlmostEqual(status.fused_vertical_speed_mps,0.)
        self.assertAlmostEqual(status.hold_fused_height_m,2.)
        self.assertAlmostEqual(status.fused_height_m,1.49,places=4)

    def test_fused_recovery_keeps_manual_coordination_gate_without_pressure(self):
        self.descend(baro=False)
        self.n.rc_manual_coordination_enabled=True
        for _ in range(9):status=self.fx.feed(distance=.6,drop=.51,baro=False)
        self.assertFalse(status.recovery_ready)
        for _ in range(12):
            candidate=self.n.control_candidate_publisher.publish.call_args.args[0]
            feedback=CeilingRcAssist(maneuver_id=self.n.motion_id,
                control_sequence=candidate.control_sequence,control_phase=self.n.state,input_valid=True)
            feedback.header.stamp=rospy.Time.now();feedback.candidate_stamp=candidate.header.stamp
            self.n._on_ceiling_rc_assist(feedback)
            status=self.fx.feed(distance=.6,drop=.51,baro=False)
        self.assertTrue(status.rc_manual_feedback_ready)
        self.assertTrue(status.recovery_ready)
        self.assertTrue(status.recovery_attitude_locked)
        self.assertFalse(status.baro_fresh)

    def test_vertical_estimate_and_range_validity_are_required(self):
        for kwargs in ({'vertical_position':False},{'flow_distance':0.},{'flow_distance':float('nan')},{'frame':'local_ned'}):
            # Each invalid sample must prevent threshold confirmation even with good pressure.
            status=self.fx.feed(distance=.6,drop=.1,pressure_drop=.8,**kwargs)
            self.assertFalse(status.height_feedback_valid)
            self.assertFalse(status.detach_height_ready)
            self.assertFalse(status.recovery_ready)

    def test_vertical_reset_cannot_be_counted_as_half_metre_descent(self):
        status=self.fx.feed(distance=.6,drop=.6,vz=0.,pressure_drop=.6)
        self.assertEqual(self.n.state,S.STATE_ABORT)
        self.assertIn('高度跳变',self.n.motion_fatal)
        self.assertFalse(status.detach_height_ready)
        self.assertFalse(status.height_feedback_valid)

    def test_stale_fused_height_never_falls_back_to_pressure(self):
        self.fx.feed(distance=.6,pressure_drop=.8)
        self.assertIsNone(self.n._height_feedback(rospy.Time.now()+rospy.Duration(1.)))
        self.assertFalse(self.n._detach_height_ready(rospy.Time.now()+rospy.Duration(1.)))

    def test_hold_reference_is_not_recaptured_during_descent(self):
        baseline=self.n.hold_fused_height_m
        self.descend(pressure_drop=.0)
        for _ in range(9):status=self.fx.feed(distance=.6,drop=.51,pressure_drop=0.)
        self.assertEqual(self.n.hold_fused_height_m,baseline)
        self.assertTrue(status.recovery_attitude_locked)
        self.fx.mode='POSCTL';self.fx.feed(distance=.6,drop=.51)
        self.assertIsNone(self.n.hold_fused_height_m)


class FusedConsentTests(unittest.TestCase):
    def test_ceiling_ch12_uses_selected_height_validity_instead_of_pressure(self):
        fx=consent.CeilingConsentTests();fx.setUp();self.addCleanup(fx.doCleanups)
        for source in ('px4_fused_hold_relative','optical_flow_laser_hold_relative'):
            fx.n.pilot_handover_request_time=rospy.Time(0)
            fx.status(height_source=source,height_feedback_valid=True,height_reference_ready=True,
                      baro_fresh=False,baro_reference_ready=False)
            fx.fx.press()
            self.assertGreater(fx.n.pilot_handover_request_time.to_sec(),0.)

    def test_manager_checks_selected_height_and_its_own_vertical_estimator(self):
        fx=consent.ManagerConsentTests();fx.setUp();m=fx.m
        for source in ('px4_fused_hold_relative','optical_flow_laser_hold_relative'):
            m.ceiling.height_source=source
            m.ceiling.height_feedback_valid=m.ceiling.height_reference_ready=True
            m.ceiling.baro_fresh=m.ceiling.baro_reference_ready=False
            m.estimator=EstimatorStatus(pos_vert_abs_status_flag=True)
            m.operator.pilot_handover_request_time=consent.at(9.5)
            self.assertTrue(m._ceiling_baro_handover_ready(fx.now))
            m.estimator.pos_vert_abs_status_flag=False
            self.assertFalse(m._ceiling_baro_handover_ready(fx.now))
            m.estimator.pos_vert_abs_status_flag=True;m.ceiling.height_feedback_valid=False
            self.assertFalse(m._ceiling_baro_handover_ready(fx.now))


class FlowLaserHeightTests(unittest.TestCase):
    def setUp(self):
        self.fx=motion.CeilingMotionLifecycleTests()
        self.fx.extra_params={
            '~detach_flow_height_enabled':True,
            '~detach_fused_height_enabled':True,
            '~detach_height_velocity_enabled':True,
            '~detach_drop_m':.40,
            '~detach_height_tolerance_m':.02,
            '~detach_height_hold_s':.30,
            '~detach_settled_speed_mps':.05,
            '~detach_max_drop_m':1.50,
        }
        self.fx.setUp();self.addCleanup(self.fx.doCleanups)
        self.n=self.fx.n
        self.fx.takeover()
        for _ in range(20):
            self.fx.feed(distance=.055,flow_distance=3.10)
        self.assertEqual(self.n.state,S.STATE_SURFACE_HOLD)
        self.assertAlmostEqual(self.n.hold_flow_height_m,3.10,places=4)
        self.n.detach_requested=True
        status=self.fx.feed(distance=.055,flow_distance=3.10)
        self.assertEqual(self.n.state,S.STATE_DETACH)
        self.assertEqual(status.height_source,'optical_flow_laser_hold_relative')

    def test_flow_laser_owns_descent_and_ignores_ekf_odom_drift(self):
        # Even if EKF odom.z drifts/jumps downward by 1.6m, flow laser drives clean separation.
        for fd,odom_drop in ((3.00,.4),(2.90,.9),(2.80,1.3),(2.70,1.6)):
            status=self.fx.feed(distance=.50,flow_distance=fd,drop=odom_drop,vz=-.12)
            self.assertEqual(self.n.state,S.STATE_DETACH)
        for _ in range(6):
            status=self.fx.feed(distance=.50,flow_distance=2.70,drop=1.6,vz=0.)
        self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
        self.assertTrue(status.detach_height_ready)
        self.assertAlmostEqual(status.descended_height_m,.40,places=4)

    def test_transient_laser_spike_and_corrupted_vz_are_held_then_resumed(self):
        # Advance past 0.3s transition ramp.
        for _ in range(6):
            self.fx.feed(dt=.06,distance=.06,flow_distance=3.08,vz=-.05)
        support=self.n.motion_controller.vertical_support
        # Replay a1aa19: laser suddenly jumps 3.08 -> 1.97m for ~0.70s while EKF pulls odom.z & vz down.
        for odom_drop,vz in ((.3,-.15),(.7,-.28),(1.1,-.38),(1.4,-.45),(1.6,-.47)):
            status=self.fx.feed(dt=.12,distance=.061,flow_distance=1.97,drop=odom_drop,vz=vz)
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertTrue(self.n.flow_height_glitch_active)
            self.assertAlmostEqual(status.descended_height_m,.02,places=3)
            self.assertNotIn('增加推力制动',status.reason)
            self.assertIn('光流测距毛刺剔除中',status.reason)
            self.assertLessEqual(-status.thrust_body_z_normalized,support+.02)
        # Laser returns to real flat floor (3.06m) and continues normal descent to 2.70m.
        status=self.fx.feed(dt=.10,distance=.08,flow_distance=3.06,drop=1.2,vz=-.08)
        self.assertFalse(self.n.flow_height_glitch_active)
        for fd in (2.95,2.85,2.75,2.70):
            self.fx.feed(dt=.10,distance=.45,flow_distance=fd,drop=1.0,vz=-.10)
        for _ in range(5):
            status=self.fx.feed(dt=.10,distance=.50,flow_distance=2.70,drop=1.0,vz=0.)
        self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
        self.assertTrue(status.detach_height_ready)

    def test_prolonged_laser_glitch_beyond_hold_window_aborts_safely(self):
        for _ in range(16):
            status=self.fx.feed(dt=.12,distance=.06,flow_distance=1.97,vz=-.05)
            if self.n.state==S.STATE_ABORT:
                break
        self.assertEqual(self.n.state,S.STATE_ABORT)
        self.assertTrue(status.detach_failed)


if __name__=='__main__':unittest.main()
