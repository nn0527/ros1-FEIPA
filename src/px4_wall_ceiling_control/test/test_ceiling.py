"""Ceiling attachment and console tests with simulated inputs."""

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
def _ceiling_approach_timeout_cases():
    """Mocked flight chain: contact entry, latched timeout, and confirmed return."""
    import unittest
    from unittest import mock

    import rospy
    from mavros_msgs.msg import State, EstimatorStatus
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Range
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand
    from px4_wall_ceiling_control.domain.owner_arbiter import OwnerArbiter, CandidateIntent
    from test_wall import _attachment_safety_cases
    CeilingDecision = _attachment_safety_cases().CeilingDecision
    from test_wall import _flight_handover_cases
    _shared = _flight_handover_cases()
    Manager = _shared.Manager
    Terminal = _shared.Terminal


    class CeilingApproachTimeoutTests(unittest.TestCase):
        def setUp(self):
            self.clock = 10.0
            self.clock_patch = mock.patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.clock))
            self.clock_patch.start()
            self.addCleanup(self.clock_patch.stop)
            params = {'~motion_control_enabled': True,
                      '~approach_settle_time_s': 0.,
                      '~approach_timeout_s': 12.,
                      '~detach_baro_height_enabled': True}
            with mock.patch.object(rospy, 'get_param', side_effect=lambda k,d=None:params.get(k,d)), \
                 mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                self.decision = CeilingDecision()
            self.refresh()
            self.decision._enter_state(S.STATE_APPROACH, rospy.Time.now(), 'test')

        def refresh(self, distance=.2, mode='OFFBOARD', requested=True):
            self.decision._on_state(State(connected=True, armed=True, mode=mode))
            odom = Odometry()
            odom.pose.pose.orientation.w = 1.
            self.decision._on_odom(odom)
            self.decision._on_range(Range(range=distance, min_range=.03, max_range=40.))
            self.decision._on_operator(OperatorCommand(
                mode=OperatorCommand.MODE_CEILING if requested else OperatorCommand.MODE_STANDBY,
                enable_control=requested))

        def expire(self):
            self.clock = 22.01
            self.refresh()
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state, S.STATE_ABORT)
            return self.decision._build_status(rospy.Time.now(), .02)

        def manager(self, status):
            with mock.patch.object(rospy, 'get_param', side_effect=lambda k,d=None:d), \
                 mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), \
                 mock.patch.object(rospy, 'ServiceProxy'), mock.patch.object(rospy, 'Timer'):
                manager = Manager()
            manager.prestream_pub = mock.Mock()
            manager.phase = Manager.ACTIVE
            manager.selected_mode = OperatorCommand.MODE_CEILING
            manager.ceiling_baro_handover_enabled = True
            manager.ceiling = status
            manager.flight = State(connected=True, armed=True, mode='OFFBOARD')
            manager.ceiling_at = manager.flight_at = manager.output_at = manager.owner_at = rospy.Time.now()
            manager.estimator_at = manager.odom_at = manager.rc_at = rospy.Time.now()
            manager.output_mode = 2
            manager.owner = 1
            manager.estimator = EstimatorStatus(attitude_status_flag=True, velocity_vert_status_flag=True, velocity_horiz_status_flag=True, pos_horiz_rel_status_flag=True)
            manager.odom = self.decision.odom
            manager.odom.twist.twist.linear.z = -.5  # No speed-settle deadlock.
            manager.rc_channels = (1500, 1500, 1625, 1500)
            manager.rc_roll_channel_index = 0
            manager.rc_pitch_channel_index = 1
            manager.rc_throttle_channel_index = 2
            manager._requested_mode = lambda now: OperatorCommand.MODE_CEILING
            manager._request_mode = mock.Mock()
            return manager

        def tick_manager(self, manager):
            with mock.patch.dict(Manager._on_timer.__globals__, kill_clear=lambda *a:True):
                manager._on_timer(None)

        def test_single_low_frame_enters_contact_control_even_when_filtered_distance_is_high(self):
            self.clock+=.05;self.refresh(.09)
            self.clock+=.05;self.refresh(.067)
            self.assertGreater(self.decision.distance_filtered_m,.067)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_ATTACH_CONTROL)

        def test_single_contact_frame_at_67_mm_enters_contact_control(self):
            self.clock+=.05;self.refresh(.067)
            self.assertTrue(self.decision._attach_confirmed(rospy.Time.now()))
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_ATTACH_CONTROL)

        def test_frame_above_67_mm_does_not_confirm_contact(self):
            self.clock+=.05;self.refresh(.0671)
            self.assertFalse(self.decision._attach_confirmed(rospy.Time.now()))
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_APPROACH)
            self.clock+=.05;self.refresh(.067)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_ATTACH_CONTROL)

        def test_one_frame_at_seven_cm_keeps_approach_until_contact_threshold(self):
            self.clock+=.05;self.refresh(.07)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_APPROACH)
            self.clock+=.05;self.refresh(.067)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state,S.STATE_ATTACH_CONTROL)

        def test_twelve_second_boundary_fault_latches_and_keeps_output(self):
            self.clock = 22.
            self.refresh()
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state, S.STATE_APPROACH)
            status = self.expire()
            self.assertTrue(status.approach_timed_out)
            self.assertTrue(self.decision.rearm_required)
            candidate = self.decision._build_control_candidate(status)
            self.assertTrue(candidate.valid)
            self.assertTrue(candidate.keep_ownership)
            self.assertFalse(candidate.acquire_request)
            arbiter = OwnerArbiter(.5, owner=1)
            event = arbiter.update(self.clock, OperatorCommand.MODE_CEILING, False,
                CandidateIntent(enabled=True, fresh=True, keep_ownership=candidate.keep_ownership,
                                candidate_valid=candidate.valid), CandidateIntent())
            self.assertEqual(event.owner, 1)
            for t in (22.1, 23., 30.):
                self.clock = t
                self.refresh(.05)
                self.decision._update_state_machine(rospy.Time.now())
                self.assertEqual(self.decision.state, S.STATE_ABORT)

        def test_cancel_does_not_release_output_before_posctl_confirmation(self):
            self.expire()
            self.refresh(requested=False)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state, S.STATE_ABORT)
            self.refresh(mode='POSCTL', requested=False)
            self.decision._update_state_machine(rospy.Time.now())
            self.assertEqual(self.decision.state, S.STATE_NORMAL_FLIGHT)
            self.assertFalse(self.decision._build_status(rospy.Time.now(), .02).keep_ownership)

        def test_timeout_requests_posctl_without_baro_baseline_and_waits_for_feedback(self):
            manager = self.manager(self.expire())
            self.assertFalse(manager.ceiling.baro_reference_ready)
            self.tick_manager(manager)
            self.assertEqual(manager.phase, Manager.RETURNING)
            manager._request_mode.assert_called_once_with('POSCTL')
            self.assertEqual(manager.owner, 1)
            manager.set_mode = mock.Mock(return_value=type('Reply', (), {'mode_sent':True})())
            with mock.patch.object(rospy, 'wait_for_service'), mock.patch.dict(Manager._send_mode_request.__globals__, kill_clear=lambda *a:True):
                manager._send_mode_request('POSCTL')
            self.assertEqual(manager.set_mode.call_args.args[0].custom_mode, 'POSCTL')
            self.assertEqual(manager.phase, Manager.RETURNING)  # RPC acceptance is not mode feedback.
            manager.flight = State(connected=False, armed=True, mode='POSCTL')
            self.tick_manager(manager)
            self.assertEqual(manager.phase, Manager.RETURNING)
            manager.flight = State(connected=True, armed=True, mode='POSCTL', manual_input=True)
            self.tick_manager(manager)
            self.assertEqual(manager.phase, Manager.LOCKED)
            self.assertFalse(manager.prestream_pub.publish.call_args.args[0].data)
            manager._request_mode.reset_mock()
            self.tick_manager(manager)  # Holding the same request cannot reenter OFFBOARD.
            self.assertEqual(manager.phase, Manager.LOCKED)
            manager._request_mode.assert_not_called()

        def test_rejected_posctl_request_retries_without_releasing_fault(self):
            manager = self.manager(self.expire())
            self.tick_manager(manager)
            manager.set_mode = mock.Mock(return_value=type('Reply', (), {'mode_sent':False})())
            with mock.patch.object(rospy, 'wait_for_service'), mock.patch.dict(Manager._send_mode_request.__globals__, kill_clear=lambda *a:True):
                manager._send_mode_request('POSCTL')
            self.assertEqual(manager.phase, Manager.RETURNING)
            self.assertFalse(manager.request_in_flight)
            manager._request_mode.reset_mock()
            self.tick_manager(manager)
            manager._request_mode.assert_called_once_with('POSCTL')
            self.assertEqual(self.decision.state, S.STATE_ABORT)
            self.assertTrue(manager.prestream_pub.publish.call_args.args[0].data)

        def test_stale_rc_or_state_blocks_posctl_rpc_then_fresh_rc_allows_return(self):
            manager = self.manager(self.expire())
            manager.rc_at = rospy.Time.from_sec(self.clock - 1.)
            self.tick_manager(manager)
            self.assertEqual(manager.phase, Manager.RETURNING)
            manager._request_mode.assert_not_called()
            manager.set_mode = mock.Mock()
            with mock.patch.object(rospy, 'wait_for_service'), mock.patch.dict(Manager._send_mode_request.__globals__, kill_clear=lambda *a:True):
                manager._send_mode_request('POSCTL')
            manager.set_mode.assert_not_called()
            manager.rc_at = rospy.Time.now()
            manager.flight_at = rospy.Time.from_sec(self.clock - 2.)
            self.assertFalse(manager._handover_ready(rospy.Time.now()))
            manager.flight_at = rospy.Time.now()
            self.tick_manager(manager)
            manager._request_mode.assert_called_once_with('POSCTL')

        def test_unrelated_fault_does_not_use_approach_timeout_return(self):
            manager = self.manager(self.expire())
            manager.ceiling.approach_timed_out = False
            self.tick_manager(manager)
            self.assertEqual(manager.phase, Manager.ACTIVE)
            manager._request_mode.assert_not_called()

        def test_confirmed_posctl_clears_terminal_intent(self):
            with mock.patch.object(rospy, 'get_param', side_effect=lambda k,d=None:d), \
                 mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), \
                 mock.patch.object(rospy, 'Timer'), mock.patch.object(rospy, 'set_param'):
                terminal = Terminal()
                terminal.mode = OperatorCommand.MODE_CEILING
                terminal._on_state(State(connected=True, armed=True, mode='OFFBOARD'))
                terminal._on_state(State(connected=True, armed=True, mode='POSCTL', manual_input=True))
            self.assertEqual(terminal.mode, OperatorCommand.MODE_STANDBY)
            self.assertFalse(terminal.detaching)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_baseline_tuning_cases():
    """Ceiling-only baseline tuning: tolerant sampling, preserved tilt/freshness gates."""
    from dataclasses import replace
    from pathlib import Path
    import math
    import unittest
    import yaml
    from px4_wall_ceiling_control.domain.ceiling_motion import CeilingMotionSettings
    from px4_wall_ceiling_control.domain.horizontal_equilibrium import HorizontalEquilibrium


    class BaselineTuningTests(unittest.TestCase):
        def setUp(self):
            self.config = yaml.safe_load((Path(__file__).parents[1] / 'config/ceiling_attachment.yaml').read_text())
            params = self.config['ceiling_attachment_decision_node']
            self.settings = CeilingMotionSettings.read(lambda key, default: params.get(key.lstrip('~'), default))

        def baseline(self):
            s = self.settings
            return HorizontalEquilibrium(window=s.motion_equilibrium_window_s,
                max_gap=s.motion_equilibrium_max_gap_s, max_spread_deg=s.motion_equilibrium_max_spread_deg)

        @staticmethod
        def q(degrees):
            angle = math.radians(degrees) / 2
            return (0., math.sin(angle), 0., math.cos(angle))

        def test_user_window_and_tolerant_hover_samples(self):
            self.assertEqual(self.settings.motion_equilibrium_window_s, .3)
            self.assertEqual(self.settings.motion_equilibrium_speed_mps, .3)
            b = self.baseline()
            for stamp, tilt in [(10., 1.), (10.23, 2.), (10.46, 3.)]:
                b.observe(stamp, self.q(tilt), True)
            self.assertTrue(b.ready)
            self.assertTrue(b.freeze(10.5))

        def test_at_least_three_frames_and_fresh_feedback_still_required(self):
            b = self.baseline()
            b.observe(10., self.q(1.), True)
            b.observe(10.4, self.q(1.), True)
            self.assertFalse(b.ready)
            b.observe(10.5, self.q(1.), True)
            self.assertTrue(b.ready)
            self.assertFalse(b.freeze(11.1))

        def test_sample_gaps_and_invalid_feedback_reset_baseline(self):
            b = self.baseline()
            for t in (10., 10.2, 10.4): b.observe(t, self.q(1.), True)
            self.assertTrue(b.ready)
            b.observe(11., self.q(1.), True)
            self.assertFalse(b.ready)
            b.observe(11.2, self.q(1.), False)
            self.assertEqual(len(b.samples), 0)

        def test_five_degree_tilt_limit_is_unchanged(self):
            b = self.baseline()
            for t in (10., 10.2, 10.4): b.observe(t, self.q(6.), True)
            self.assertFalse(b.ready)

        def test_excessive_relaxation_is_rejected(self):
            for fields in ({'motion_equilibrium_speed_mps': .31},
                           {'motion_equilibrium_max_gap_s': 1.1},
                           {'motion_equilibrium_max_spread_deg': 5.1}):
                with self.assertRaises(ValueError): replace(self.settings, **fields)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_ch12_handover_cases():
    """Ceiling recovery requires fresh pilot confirmation; no live transports."""
    import json
    import unittest
    from unittest import mock
    import rospy
    from mavros_msgs.msg import State
    from geometry_msgs.msg import Quaternion
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand as Op, AttachmentControlCandidate as C
    motion = _ceiling_motion_cases()
    from test_wall import _rc_wall_toggle_cases
    terminal = _rc_wall_toggle_cases()
    from test_wall import _flight_handover_cases
    manager = _flight_handover_cases()


    def at(t): return rospy.Time.from_sec(t)


    class RecoveryHoldTests(unittest.TestCase):
        def setUp(self):
            self.fx = motion.CeilingMotionLifecycleTests()
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.n = self.fx.n
            self.fx.hold(); self.n.detach_requested = True
            self.fx.feed(distance=.055)
            status = self.fx.feed(distance=.6, drop=.51, vz=-.4)
            self.assertFalse(status.recovery_attitude_locked)

        def stable(self):
            for _ in range(8): status = self.fx.feed(distance=.6, drop=.51, tilt=.03)
            self.assertTrue(status.recovery_ready)
            self.assertTrue(status.recovery_attitude_locked)
            return status

        def test_wait_keeps_xy_feedback_and_ownership_after_readiness_lock(self):
            status = self.stable()
            locked, stamp = self.n.motion_recovery_attitude, status.recovery_lock_time
            for _ in range(10):
                status = self.fx.feed(distance=.6, drop=.48, tilt=.05, x=.30, vx=.15)
                self.assertTrue(status.keep_ownership)
                self.assertEqual(status.recovery_lock_time, stamp)
            from px4_wall_ceiling_control.domain.geometry import rotate_vector
            self.assertLess(rotate_vector(tuple(getattr(status.attitude_setpoint,k) for k in 'xyzw'), (0.,0.,1.))[0], 0.)
            self.assertNotEqual(tuple(getattr(status.attitude_setpoint,k) for k in 'xyzw'), locked)
            self.assertEqual(self.n.motion_controller.xy, (0., 0.))
            above = status.target_vertical_speed_mps
            for _ in range(10): status = self.fx.feed(distance=.6, drop=.58)
            self.assertGreater(status.target_vertical_speed_mps, above)
            candidate = self.n.control_candidate_publisher.publish.call_args.args[0]
            self.assertFalse(candidate.ceiling_rc_assist_blocked)

        def test_healthy_wait_does_not_timeout_or_auto_release_after_fifteen_seconds(self):
            self.stable()
            for _ in range(170): status = self.fx.feed(distance=.6,drop=.51,tilt=.03)
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.assertTrue(status.recovery_attitude_locked)
            self.assertTrue(status.keep_ownership)
            self.assertFalse(status.fault_detected)

        def test_unstable_feedback_cannot_reanchor_or_authorize_handover(self):
            status = self.stable()
            locked, stamp = self.n.motion_recovery_attitude, status.recovery_lock_time
            status = self.fx.feed(distance=.6, drop=.60, tilt=.05)
            self.assertFalse(status.recovery_ready)
            self.assertTrue(status.recovery_attitude_locked)
            self.assertEqual(self.n.motion_recovery_attitude, locked)
            for _ in range(9): status = self.fx.feed(distance=.6, drop=.51, tilt=.02)
            self.assertTrue(status.recovery_ready)
            self.assertEqual(status.recovery_lock_time, stamp)
            self.assertEqual(self.n.motion_recovery_attitude, locked)

        def test_fault_and_new_cycle_clear_the_lock(self):
            self.stable()
            self.n._enter_state(S.STATE_ABORT,rospy.Time.now(),'test fault')
            self.assertIsNone(self.n.motion_recovery_attitude)
            self.assertEqual(self.n.motion_recovery_lock_time,at(0))


    class RecoveryBandTests(unittest.TestCase):
        def setUp(self):
            self.fx = motion.CeilingMotionLifecycleTests()
            self.fx.extra_params = {'~detach_fused_height_enabled': True,
                '~detach_height_velocity_enabled': True, '~detach_drop_m': .4,
                '~detach_height_tolerance_m': .1, '~recovery_height_tolerance_m': .1}
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.n = self.fx.n
            self.fx.hold(); self.n.detach_requested = True
            self.fx.feed(distance=.6)

        def test_thirty_to_fifty_cm_can_enter_recovery_and_wait_without_centre_pull(self):
            for drop in (.1, .2): self.fx.feed(distance=.6, drop=drop, vz=-.1)
            for _ in range(15): status = self.fx.feed(distance=.6, drop=.31)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.assertTrue(status.recovery_ready)
            stamp = status.recovery_lock_time
            for drop in (.30, .304, .4, .496, .50):
                for _ in range(12): status = self.fx.feed(distance=.6, drop=drop)
                self.assertTrue(status.recovery_ready)
                self.assertAlmostEqual(status.target_vertical_speed_mps, 0.)
                self.assertEqual(status.recovery_lock_time, stamp)
                self.assertTrue(status.keep_ownership)
            for drop in (.29, .51):
                for _ in range(12): status = self.fx.feed(distance=.6, drop=drop)
                self.assertFalse(status.recovery_ready)
                self.assertTrue(status.keep_ownership)
                if drop < .3: self.assertLess(status.target_vertical_speed_mps, 0.)
                else: self.assertGreater(status.target_vertical_speed_mps, 0.)

        def test_height_band_does_not_authorize_drifting_or_moving_handover(self):
            for drop in (.1, .2, .3): self.fx.feed(distance=.6, drop=drop, vz=-.1)
            for _ in range(15): self.fx.feed(distance=.6, drop=.4)
            for _ in range(12): status = self.fx.feed(distance=.6, drop=.4, vx=.3)
            self.assertFalse(status.recovery_ready)
            self.assertTrue(status.keep_ownership)


    class CeilingConsentTests(unittest.TestCase):
        def setUp(self):
            self.fx = terminal.MixedOperatorTest()
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.n = n = self.fx.node
            n.mode=Op.MODE_CEILING; n.detaching=True; n.flight_mode='OFFBOARD'
            n._on_state(State(connected=True,armed=True,mode="OFFBOARD"))
            n.pilot_handover_request_time=at(0)
            self.status()

        def status(self, **values):
            c=S(state=S.STATE_RECOVERY_HOVER,recovery_ready=True,recovery_attitude_locked=True,
                keep_ownership=True,odom_fresh=True,baro_fresh=True,baro_reference_ready=True,detach_height_ready=True)
            c.header.stamp=at(self.fx.now);c.recovery_lock_time=at(self.fx.now-.1)
            for k,v in values.items():setattr(c,k,v)
            self.n._on_ceiling_status(c);self.n.flight_at=at(self.fx.now)
            return c

        def test_early_edge_not_queued_and_third_edge_independent_of_start_target(self):
            self.status(recovery_attitude_locked=False,recovery_ready=False)
            self.fx.press();self.assertEqual(self.n.pilot_handover_request_time,at(0))
            self.status()
            self.fx.press();event=self.n.pilot_handover_request_time
            self.assertGreater(event.to_sec(),0)
            self.n.ceiling_detach_pub.publish.assert_not_called()
            self.status();self.fx.press()
            self.assertEqual(self.n.pilot_handover_request_time,event)
            self.n._on_state(State(connected=True,armed=True,mode='POSCTL'))
            self.assertEqual(self.n.pilot_handover_request_time,at(0))

        def test_console_confirmation_checks_recovery_stamp_and_live_readiness(self):
            status = self.status(recovery_ready=False)
            lock_time = status.recovery_lock_time.to_sec()
            for request_id, time_value in (("unstable", lock_time), ("stale", lock_time - 1)):
                request = {"id": request_id, "command": "ceiling_handover", "recovery_lock_time": time_value}
                self.n._on_command(String(data=json.dumps(request)))
                reply = json.loads(self.n.command_ack_pub.publish.call_args.args[0].data)
                self.assertFalse(reply["accepted"])
                self.assertEqual(self.n.pilot_handover_request_time, at(0))
                self.status()
            request = {"id": "ready", "command": "ceiling_handover", "recovery_lock_time": lock_time}
            self.n._on_command(String(data=json.dumps(request)))
            reply = json.loads(self.n.command_ack_pub.publish.call_args.args[0].data)
            self.assertTrue(reply["accepted"])
            self.assertEqual(reply["pilot_handover_request_time"], self.fx.now)
            intent = self.n.command_pub.publish.call_args.args[0]
            self.assertEqual(intent.pilot_handover_request_time, at(self.fx.now))

        def test_stale_unstable_kill_and_future_lock_cannot_grant_consent(self):
            for values in ({'recovery_ready':False},{'fault_detected':True},{'detach_failed':True},
                           {'recovery_lock_time':at(20)},{'header':type(self.status().header)(stamp=at(1))}):
                self.status(**values);self.n._on_wall_toggle()
                self.assertEqual(self.n.pilot_handover_request_time,at(0))
            self.status();self.n.kill_guard_enabled=True;self.n._kill_report=lambda:{'valid':True,'active':True}
            self.n._on_wall_toggle();self.assertEqual(self.n.pilot_handover_request_time,at(0))


    class ManagerConsentTests(unittest.TestCase):
        def setUp(self):
            self.now=at(10)
            self.m=m=manager.Manager.__new__(manager.Manager)
            m.ceiling=S(state=S.STATE_RECOVERY_HOVER,recovery_ready=True,recovery_attitude_locked=True,
                detach_height_ready=True,baro_fresh=True,baro_reference_ready=True)
            m.ceiling.header.stamp=self.now;m.ceiling.recovery_lock_time=at(9)
            m.ceiling_at=self.now;m.status_timeout_s=.5;m.operator_timeout_s=.5
            m.ceiling_baro_handover_enabled=True;m.selected_mode=Op.MODE_CEILING
            m._ceiling_position_ready=lambda now:True
            m.operator=Op(mode=Op.MODE_CEILING,enable_control=True,source='terminal')
            m.operator.header.stamp=self.now;m.operator_at=self.now

        def test_manager_needs_later_consent_and_all_live_recovery_conditions(self):
            m=self.m
            for event in (0,8.9,9,11):
                m.operator.pilot_handover_request_time=at(event)
                self.assertFalse(m._ceiling_baro_handover_ready(self.now))
            m.operator.pilot_handover_request_time=at(9.5)
            self.assertTrue(m._ceiling_baro_handover_ready(self.now))
            for field in ('recovery_ready','recovery_attitude_locked','detach_height_ready','baro_fresh','baro_reference_ready'):
                setattr(m.ceiling,field,False);self.assertFalse(m._ceiling_baro_handover_ready(self.now));setattr(m.ceiling,field,True)
            m.operator_at=at(1);self.assertFalse(m._ceiling_baro_handover_ready(self.now))
            m.operator_at=self.now;m.operator.mode=Op.MODE_WALL
            self.assertFalse(m._ceiling_baro_handover_ready(self.now))
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_closed_loop_ascent_cases():
    """Distance-closed ascent and contact confirmation, including loss/timeout boundaries."""
    import sys
    from pathlib import Path
    import unittest
    import rospy
    from sensor_msgs.msg import Range
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    lifecycle = _ceiling_motion_cases()


    class ClosedLoopAscentTests(unittest.TestCase):
        def setUp(self):
            self.f = lifecycle.CeilingMotionLifecycleTests(methodName='runTest')
            self.f.extra_params = {'~wall_contact_distance_m': .067, '~abort_land_on_fault': True}
            self.f.setUp()
            self.addCleanup(self.f.doCleanups)
            self.n = self.f.n

        def take_over(self, distance=3.):
            for _ in range(14):
                self.f.feed(distance=distance)
            self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.f.mode = 'OFFBOARD'
            self.f.feed(distance=distance)
            self.f.feed(distance=distance)
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def test_valid_distant_ceiling_can_take_over_and_invalid_range_cannot(self):
            for d in (1.01, 3., 10., 30.):
                self.f.feed(distance=d)
                self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.f.feed(distance=255.)
            self.assertFalse(self.n._activation_ready(rospy.Time.now()))
            self.take_over(3.)
            self.assertGreater(self.n.approach_budget_s, 12.)

        def test_far_start_keeps_ascending_after_old_twelve_second_deadline(self):
            self.take_over(3.)
            for _ in range(140):
                self.f.feed(distance=3.)
            self.assertEqual(self.n.state, S.STATE_APPROACH)
            self.assertGreater(self.n.motion_last_target_vz, 0.)

        def test_distance_loop_slows_near_contact_and_never_exceeds_speed_cap(self):
            self.take_over()
            speeds = []
            for d in (3., .5, .2, .1, .07):
                self.f.feed(distance=d)
                speeds.append(self.n._closed_loop_approach_velocity(rospy.Time.now()))
            self.assertTrue(all(0. <= v <= .15 for v in speeds))
            self.assertGreater(speeds[0], speeds[-1])
            self.assertLess(speeds[-1], .02)
            previous = self.n.motion_last_target_vz
            self.f.feed(distance=255.)
            self.assertEqual(self.n._closed_loop_approach_velocity(rospy.Time.now()), 0.)
            self.assertLessEqual(self.n.motion_last_target_vz, previous)
            for _ in range(10):
                self.f.feed(distance=255.)
            self.assertEqual(self.n.motion_last_target_vz, 0.)

        def test_single_near_frame_enters_contact_control_never_hold(self):
            self.take_over()
            self.f.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_ATTACH_CONTROL)
            self.assertEqual(self.n.motion_controller.vz_target, 0.)
            self.assertEqual(self.n.motion_last_target_vz, 0.)
            self.assertAlmostEqual(self.n.attach_thrust_command,self.n._surface_hold_thrust())

        def test_contact_uses_hold_thrust_immediately_but_needs_stable_samples(self):
            self.take_over()
            self.f.feed(distance=.055)
            started = self.f.clock
            previous = self.n.attach_thrust_command
            while self.n.state == S.STATE_ATTACH_CONTROL and self.f.clock-started < 4.5:
                self.f.feed(distance=.055)
                current = self.n.attach_thrust_command
                self.assertAlmostEqual(current,self.n._surface_hold_thrust())
                previous = current
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.assertGreaterEqual(self.f.clock-started, .5)
            self.assertLessEqual(abs(previous-self.n.surface_hold_thrust), .00501)

        def test_repeated_timer_cannot_confirm_contact(self):
            self.take_over()
            self.f.feed(distance=.055)
            self.n.distance_filtered_m = .055
            self.n.attach_thrust_command = self.n.surface_hold_thrust
            self.n._closed_loop_contact_ready(rospy.Time.now())
            for _ in range(30):
                self.f.clock += .02
                self.n._closed_loop_contact_ready(rospy.Time.now())
            self.assertFalse(self.n._closed_loop_contact_ready(rospy.Time.now()))

        def test_unstable_contact_cannot_enter_hold(self):
            self.take_over()
            self.f.feed(distance=.055)
            for _ in range(20):
                self.f.feed(distance=.055, vz=.12)
            self.assertEqual(self.n.state, S.STATE_ATTACH_CONTROL)
            self.assertFalse(self.n._closed_loop_contact_ready(rospy.Time.now()))

        def test_fast_arrival_brakes_before_contact_control(self):
            self.take_over()
            self.f.feed(distance=.06, vz=.15)
            self.assertEqual(self.n.state, S.STATE_APPROACH)
            self.assertLess(self.n._closed_loop_approach_velocity(rospy.Time.now()), .01)
            self.f.feed(distance=.06, vz=.05)
            self.assertEqual(self.n.state, S.STATE_ATTACH_CONTROL)

        def test_range_loss_stops_ascent_then_aborts_instead_of_waiting_forever(self):
            self.take_over()
            for _ in range(25):
                self.f.feed(distance=255.)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertIn('flow height lost', self.n.last_reason)

        def test_contact_range_loss_cannot_increase_pressure_or_enter_hold(self):
            self.take_over()
            self.f.feed(distance=.065)
            thrust = self.n.attach_thrust_command
            for _ in range(5):
                self.f.feed(distance=255.)
            self.assertEqual(self.n.state, S.STATE_ATTACH_CONTROL)
            self.assertAlmostEqual(self.n.attach_thrust_command, thrust)
            self.assertIsNone(self.n.contact_stable_since)

        def test_total_budget_runs_even_when_range_wait_freezes_state_timer(self):
            self.take_over()
            self.n.approach_budget_s = .3
            for _ in range(5):
                self.f.feed(distance=255.)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertIn('time budget', self.n.last_reason)

        def test_ascent_travel_limit_aborts(self):
            self.take_over()
            self.n.approach_ascent_limit_m = .2
            for i in range(1, 5):
                self.f.feed(distance=3.-i*.1, drop=-i*.1)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertIn('travel limit', self.n.last_reason)

        def test_flow_distance_invalid_blocks_ready_and_contact_confirmation(self):
            self.take_over()
            self.f.feed(distance=.055)
            self.f.feed(distance=.055, flow_distance=0.)
            self.assertFalse(self.n.motion_ready)
            self.assertFalse(self.n._closed_loop_contact_ready(rospy.Time.now()))

        def test_unstable_contact_times_out_instead_of_becoming_hold(self):
            self.take_over()
            self.f.feed(distance=.065)
            for _ in range(55):
                self.f.feed(distance=.065,vz=.12)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertIn('stable ceiling', self.n.last_reason)

        def test_too_close_contact_uses_hold_thrust_and_can_confirm(self):
            self.take_over()
            self.n.surface_hold_thrust=.55
            self.f.feed(distance=.024,range_min=0.)
            self.assertEqual(self.n.state,S.STATE_ATTACH_CONTROL)
            self.assertAlmostEqual(self.n.attach_thrust_command,.55)
            for _ in range(10):status=self.f.feed(distance=.014,range_min=0.)
            self.assertEqual(self.n.state,S.STATE_SURFACE_HOLD)
            self.assertAlmostEqual(-status.thrust_body_z_normalized,.55)

        def test_fast_in_range_approach_uses_exact_hold_pressure_not_velocity_formula(self):
            self.take_over()
            self.n.surface_hold_thrust=.55
            self.n.motion_controller.vertical_support=.35
            status=self.f.feed(distance=.06,vz=.15)
            self.assertEqual(self.n.state,S.STATE_APPROACH)
            self.assertAlmostEqual(-status.thrust_body_z_normalized,.55)
            self.assertEqual(status.target_vertical_speed_mps,0.)
            self.assertEqual(status.approach_velocity_z_enu_mps,0.)

        def test_contact_speed_limit_is_independent_of_detach_limit(self):
            self.take_over()
            self.n.detach_settled_speed_mps=.01
            self.assertEqual(self.n.contact_settled_speed_mps,.1)
            for _ in range(12):self.f.feed(distance=.024,vz=.06,range_min=0.)
            self.assertEqual(self.n.state,S.STATE_SURFACE_HOLD)

        def test_boundary_is_inclusive_and_far_sample_does_not_select_hold_pressure(self):
            self.take_over()
            self.n.surface_hold_thrust=.55
            self.f.feed(distance=.068,vz=.15)
            self.assertFalse(self.n._contact_pressure_requested(rospy.Time.now()))
            self.f.feed(distance=.067,vz=.15)
            self.assertTrue(self.n._contact_pressure_requested(rospy.Time.now()))
            self.assertAlmostEqual(self.n.attach_thrust_command,.55)

        def test_paused_or_invalid_feedback_cannot_select_direct_pressure(self):
            self.take_over()
            self.f.feed(distance=.06,vz=.15)
            self.n.motion_paused=True
            self.assertFalse(self.n._contact_pressure_requested(rospy.Time.now()))
            self.n.motion_paused=False
            self.f.feed(distance=255.)
            self.assertFalse(self.n._contact_pressure_requested(rospy.Time.now()))


        def test_old_near_frame_followed_by_far_frame_cannot_enter_contact(self):
            self.take_over()
            now = rospy.Time.now()
            self.n._on_range(Range(range=.055, min_range=.03, max_range=40.))
            self.n._on_range(Range(range=.10, min_range=.03, max_range=40.))
            self.n._update_state_machine(now)
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def test_complete_new_contact_then_detach_and_stable_recovery(self):
            self.take_over()
            for _ in range(42):
                self.f.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.n.detach_requested = True
            self.f.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_DETACH)
            self.f.feed(distance=.6, drop=.51, vz=-.2)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            for _ in range(10):
                status = self.f.feed(distance=.6, drop=.51)
            self.assertTrue(status.recovery_ready)
            self.assertTrue(status.recovery_attitude_locked)
            self.assertTrue(status.keep_ownership)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)  # Still requires CH12 consent.

        def test_initial_world_height_is_not_an_activation_limit(self):
            for _ in range(14):
                self.f.feed(distance=3., drop=-18.)
            self.f.mode = 'OFFBOARD'
            for _ in range(2):
                self.f.feed(distance=3., drop=-18.)
            self.assertEqual(self.n.state, S.STATE_APPROACH)
            self.assertAlmostEqual(self.n.approach_start_z, 20.)
            self.assertAlmostEqual(self.n.approach_ascent_limit_m, 3.3)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_console_flow_cases():
    import unittest
    import json
    from unittest import mock
    import rospy
    from sensor_msgs.msg import Range, FluidPressure
    from nav_msgs.msg import Odometry
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand, SensorHealth
    from test_wall import _attachment_safety_cases
    CeilingDecision = _attachment_safety_cases().CeilingDecision
    from test_wall import _flight_handover_cases
    _shared = _flight_handover_cases()
    Manager = _shared.Manager
    Terminal = _shared.Terminal
    from std_msgs.msg import String, UInt8
    from mavros_msgs.msg import State

    class CeilingConsoleFlowTests(unittest.TestCase):
        def setUp(self):
            self.clock = 10.0
            self.time = mock.patch.object(rospy.Time, "now", side_effect=lambda: rospy.Time.from_sec(self.clock));self.time.start();self.addCleanup(self.time.stop)
            overrides={"~motion_control_enabled":True,"~wall_contact_distance_m":.056,"~surface_hold_thrust":.5,"~hover_thrust":.45,"~detach_drop_m":.2,"~detach_timeout_s":10.}
            with mock.patch.object(rospy,"get_param",side_effect=lambda k,d=None:overrides.get(k,d)),mock.patch.object(rospy,"Publisher"),mock.patch.object(rospy,"Subscriber"),mock.patch.object(rospy,"Timer"):
                self.n=CeilingDecision()
            self.n.motion_ready=True
            self.n._flight_ready=self.n._arm_requested=self.n._mode_requested=lambda *a:True
            self.odom(2.)
        def odom(self,z,vz=0):
            m=Odometry();m.pose.pose.position.z=z;m.pose.pose.orientation.w=1;m.twist.twist.linear.z=vz
            self.n._on_odom(m)
        def sample(self,t,d):
            self.clock=t;self.n._on_range(Range(range=d,min_range=.03,max_range=40.))
        def test_invalid_range_pauses_approach_and_preserves_timeout_budget(self):
            self.n.approach_settle_time_s=0.0
            self.n._enter_state(S.STATE_APPROACH,rospy.Time.now(),"test")
            self.sample(10,.5);self.n._update_state_machine(rospy.Time.now())
            for t in [11,15,25]:
                self.sample(t,255);self.odom(2.);self.n._update_state_machine(rospy.Time.now())
                self.assertEqual(self.n.state,S.STATE_APPROACH)
                status=self.n._build_status(rospy.Time.now(),.02)
                self.assertEqual(status.approach_velocity_z_enu_mps,0.)
                self.assertTrue(status.candidate_valid)
            self.sample(25.1,.5);self.odom(2.);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_APPROACH)
            self.assertGreater(self.n._build_status(rospy.Time.now(),.02).approach_velocity_z_enu_mps,0.)
        def test_hold_invalid_range_keeps_point_five_and_allows_detach(self):
            self.n._enter_state(S.STATE_SURFACE_HOLD,rospy.Time.now(),"test")
            self.sample(10,255);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_SURFACE_HOLD)
            status=self.n._build_status(rospy.Time.now(),.02)
            self.assertFalse(status.range_fresh);self.assertFalse(status.fault_detected)
            self.assertAlmostEqual(status.thrust_body_z_normalized,-.5)
            self.n.detach_requested=True;self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertTrue(self.n._build_status(rospy.Time.now(),.02).candidate_valid)
            for t in [10.1,10.2,10.3,10.4]:
                self.clock=t;self.odom(1.8);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
        def test_invalid_range_does_not_hide_missing_odometry(self):
            self.n.approach_settle_time_s=0.0
            self.n._enter_state(S.STATE_APPROACH,rospy.Time.now(),"test")
            self.sample(12,255);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_ABORT)
        def baro_hold(self):
            self.n.detach_baro_height_enabled=True;self.n.detach_drop_m=.5
            self.n._on_pressure(FluidPressure(fluid_pressure=101325.))
            self.n._enter_state(S.STATE_SURFACE_HOLD,rospy.Time.now(),"hold")
        def pressure_drop(self,drop):
            p=self.n.hold_pressure_pa*(1.+drop/44330.)**(1./.190294957)
            self.n._on_pressure(FluidPressure(fluid_pressure=p))
        def test_baro_reference_is_hold_not_detach_click_or_odometry(self):
            self.baro_hold();reference=self.n.hold_pressure_pa
            self.pressure_drop(.12);self.odom(80.)
            self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.assertEqual(self.n.hold_pressure_pa,reference)
            self.assertEqual(self.n.detach_start_height_m,0.)
            self.assertAlmostEqual(self.n._height_feedback(rospy.Time.now()),-.12,places=6)
        def test_baro_threshold_enters_recovery_instead_of_releasing_output(self):
            self.baro_hold();self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.odom(1.,-2.)
            self.pressure_drop(.49);self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            self.pressure_drop(.501);self.assertTrue(self.n._detach_height_ready(rospy.Time.now()))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.assertTrue(self.n._build_status(rospy.Time.now(),.02).detach_height_ready)
            self.assertAlmostEqual(-self.n._detach_thrust(.02),self.n.hover_thrust)
        def test_baro_stale_invalid_and_missing_reference_cannot_complete(self):
            self.baro_hold();self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.pressure_drop(.6);self.clock=12.;self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            for value in [0.,float('nan'),255.]:
                self.n._on_pressure(FluidPressure(fluid_pressure=value))
                self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            self.n.hold_pressure_pa=None;self.n._on_pressure(FluidPressure(fluid_pressure=101330.))
            self.assertIsNone(self.n._height_feedback(rospy.Time.now()))
        def test_new_hold_uses_new_reference_and_posctl_confirmation_clears_it(self):
            self.baro_hold();self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.pressure_drop(.6);self.n._detach_height_ready(rospy.Time.now())
            self.n._enter_state(S.STATE_RECOVERY_HOVER,rospy.Time.now(),"recovery")
            self.n.motion_recovery_ready=True
            self.n._on_state(State(connected=True,armed=True,mode='POSCTL'))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_NORMAL_FLIGHT)
            self.assertIsNone(self.n.hold_pressure_pa)
            self.n._on_pressure(FluidPressure(fluid_pressure=100100.))
            self.n._enter_state(S.STATE_SURFACE_HOLD,rospy.Time.now(),"second hold")
            self.assertEqual(self.n.hold_pressure_pa,100100.)
        def confirm_ceiling(self, manager):
            now = rospy.Time.now()
            manager.ceiling.header.stamp = now
            manager.ceiling.recovery_attitude_locked = True
            manager.ceiling.recovery_lock_time = now-rospy.Duration(.2)
            manager.operator = OperatorCommand(mode=OperatorCommand.MODE_CEILING,enable_control=True,source='terminal')
            manager.operator.header.stamp = now
            manager.operator.pilot_handover_request_time = now-rospy.Duration(.1)
            manager.operator_at = now
            manager.operator_timeout_s = .5

        def test_baro_manager_bypasses_speed_gate_but_never_stale_pressure(self):
            m=Manager.__new__(Manager);m.ceiling_baro_handover_enabled=True
            m.selected_mode=OperatorCommand.MODE_CEILING;m.status_timeout_s=.5
            m.ceiling_at=m.output_at=m.estimator_at=m.odom_at=rospy.Time.now()
            m.output_mode=2;m.output_timeout_s=.3;m.estimator_timeout_s=1.5;m.odom_timeout_s=.5
            m.estimator=type('Estimate',(),{'attitude_status_flag':True,'velocity_vert_status_flag':True,'velocity_horiz_status_flag':True,'pos_horiz_rel_status_flag':True,'const_pos_mode_status_flag':False})()
            m.odom=self.n.odom;m.odom.twist.twist.linear.z=-2.;m.odom.twist.twist.angular.y=2.
            m.ceiling=S(state=S.STATE_RECOVERY_HOVER,recovery_ready=True,detach_height_ready=True,baro_fresh=True,baro_reference_ready=True)
            self.confirm_ceiling(m)
            self.assertTrue(m._handover_ready(rospy.Time.now()))
            m.ceiling.baro_fresh=False;self.assertFalse(m._handover_ready(rospy.Time.now()))
            m.ceiling.baro_fresh=True;self.clock=11.;self.assertFalse(m._handover_ready(rospy.Time.now()))
        def test_baro_descent_remains_commanded_just_before_half_metre(self):
            self.baro_hold();self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.pressure_drop(.499);self.odom(10.,0.)
            self.assertLess(-self.n._detach_thrust(.02),self.n.hover_thrust)
        def test_baro_timer_waits_for_ch12_before_requesting_posctl_without_owner_release(self):
            with mock.patch.object(rospy,"get_param",side_effect=lambda k,d=None:d), mock.patch.object(rospy,"Publisher"), mock.patch.object(rospy,"Subscriber"), mock.patch.object(rospy,"ServiceProxy"), mock.patch.object(rospy,"Timer"):
                m=Manager()
            m.ceiling_baro_handover_enabled=True;m.phase=Manager.ACTIVE
            m.selected_mode=OperatorCommand.MODE_CEILING
            m.flight=State(connected=True,armed=True,mode='OFFBOARD');m.flight_at=rospy.Time.now()
            m.owner=1;m.output_mode=2;m.owner_at=m.output_at=rospy.Time.now()
            m.estimator=type('Estimate',(),{'attitude_status_flag':True,'velocity_vert_status_flag':True,'velocity_horiz_status_flag':True,'pos_horiz_rel_status_flag':True,'const_pos_mode_status_flag':False})()
            m.estimator_at=m.odom_at=m.ceiling_at=rospy.Time.now()
            m.odom=self.n.odom;m.odom.twist.twist.linear.z=-2.
            m.ceiling=S(state=S.STATE_RECOVERY_HOVER,recovery_ready=True,detach_height_ready=True,baro_fresh=True,baro_reference_ready=True,reason='reached')
            m._requested_mode=lambda now:OperatorCommand.MODE_CEILING
            m._request_mode=mock.Mock()
            m.ceiling.header.stamp=rospy.Time.now();m.ceiling.recovery_attitude_locked=True
            m.ceiling.recovery_lock_time=rospy.Time.now()-rospy.Duration(.2)
            with mock.patch.dict(Manager._on_timer.__globals__,kill_clear=lambda *a:True):
                m._on_timer(None)
            self.assertEqual(m.phase,Manager.ACTIVE)
            m._request_mode.assert_not_called()
            self.confirm_ceiling(m)
            with mock.patch.dict(Manager._on_timer.__globals__,kill_clear=lambda *a:True):
                m._on_timer(None)
            self.assertEqual(m.phase,Manager.RETURNING)
            m._request_mode.assert_called_once_with('POSCTL')
            self.assertEqual(m.owner,1)
        def test_ros1_hpa_and_si_pa_normalize_to_same_height(self):
            self.n.detach_baro_height_enabled=True;self.n.detach_drop_m=.5
            self.n._on_pressure(FluidPressure(fluid_pressure=975.659))
            self.n._enter_state(S.STATE_SURFACE_HOLD,rospy.Time.now(),"hold")
            self.assertAlmostEqual(self.n.hold_pressure_pa,97565.9)
            self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            pressure_pa=self.n.hold_pressure_pa*(1.+.501/44330.)**(1./.190294957)
            for value in [pressure_pa/100.,pressure_pa]:
                self.n._on_pressure(FluidPressure(fluid_pressure=value))
                self.assertAlmostEqual(self.n._height_feedback(rospy.Time.now()),-.501,places=6)
                self.assertTrue(self.n._detach_height_ready(rospy.Time.now()))
        def ack_operator(self):
            with mock.patch.object(rospy,"get_param",side_effect=lambda k,d=None:d),mock.patch.object(rospy,"Publisher"),mock.patch.object(rospy,"Subscriber"),mock.patch.object(rospy,"Timer"),mock.patch.object(rospy,"set_param"):
                n=Terminal()
            n._on_state(State(connected=True,armed=True,mode='POSCTL'))
            n.command_pub=mock.Mock();n.command_ack_pub=mock.Mock()
            return n
        def test_ceiling_json_request_is_acknowledged_and_published_immediately(self):
            n=self.ack_operator()
            with mock.patch.object(rospy,"set_param"):
                n._on_command(String(data=json.dumps({'id':'r1','command':'ceiling'})))
            reply=json.loads(n.command_ack_pub.publish.call_args.args[0].data)
            self.assertTrue(reply['accepted']);self.assertEqual(reply['id'],'r1')
            intent=n.command_pub.publish.call_args.args[0]
            self.assertEqual(intent.mode,OperatorCommand.MODE_CEILING);self.assertTrue(intent.enable_control)
        def test_duplicate_request_id_does_not_restart_intent(self):
            n=self.ack_operator();request=String(data=json.dumps({'id':'r1','command':'ceiling'}))
            with mock.patch.object(rospy,"set_param"):
                n._on_command(request);n._on_command(request)
            self.assertEqual(n.command_pub.publish.call_count,1)
            self.assertEqual(n.command_ack_pub.publish.call_count,2)
        def test_ack_rejects_active_kill_disarmed_wrong_mode_and_stale_flight(self):
            for fault in ['kill','disarmed','mode','stale']:
                n=self.ack_operator()
                if fault=='kill':n.kill_guard_enabled=True;n._kill_report=lambda:{'valid':True,'active':True}
                if fault=='disarmed':n.flight_armed=False
                if fault=='mode':n.flight_mode='AUTO.LOITER'
                if fault=='stale':n.flight_at=rospy.Time.from_sec(5.)
                n._on_command(String(data=json.dumps({'id':'r1','command':'ceiling'})))
                self.assertFalse(json.loads(n.command_ack_pub.publish.call_args.args[0].data)['accepted'])
                n.command_pub.publish.assert_not_called();self.assertEqual(n.mode,OperatorCommand.MODE_STANDBY)
        def test_ceiling_takeover_ignores_speed_magnitude_but_requires_fresh_valid_odom(self):
            m=Manager.__new__(Manager);m.ceiling_distance_gate_enabled=True;m.selected_mode=OperatorCommand.MODE_CEILING
            m.ceiling=S(activation_ready=True);m.ceiling_at=rospy.Time.now();m.status_timeout_s=.5
            m.odom=self.n.odom;m.odom_at=rospy.Time.now();m.odom_timeout_s=.5;m.odom_twist_in_child_frame=True
            for speed in (.6,-1.0):
                m.odom.twist.twist.linear.z=speed
                self.assertTrue(m._ceiling_takeover_ready(rospy.Time.now()))
            m.odom_at=rospy.Time.from_sec(5.)
            self.assertFalse(m._ceiling_takeover_ready(rospy.Time.now()))
            self.assertIn('里程计',m._ceiling_wait_reason(rospy.Time.now()))
        def test_ceiling_decision_enters_approach_with_speed_above_old_gate(self):
            self.odom(2.,.6)
            for t in [10.,10.1,10.2,10.3]:self.sample(t,.8)
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_CEILING_ARMED)
            self.clock += .01
            self.n._on_ceiling_owner(UInt8(data=1))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_APPROACH)
        def test_one_metre_single_frame_qualifies_without_hold_time(self):
            self.sample(10,1.01);self.assertFalse(self.n._activation_ready(rospy.Time.now()))
            self.sample(10.1,1.);self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.sample(10.11,1.01);self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.clock=10.8;self.assertFalse(self.n._activation_ready(rospy.Time.now()))

        def test_invalid_and_stale_frames_cannot_qualify_entry(self):
            self.sample(10,.8);self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.sample(10.1,255);self.assertFalse(self.n._activation_ready(rospy.Time.now()))
            self.sample(10.2,.8);self.assertTrue(self.n._activation_ready(rospy.Time.now()))
            self.clock=11.;self.assertFalse(self.n._activation_ready(rospy.Time.now()))
            self.sample(11.1,.8);self.assertTrue(self.n._activation_ready(rospy.Time.now()))

        def test_health_invalid_resets_gate_between_valid_ranges(self):
            for t in [10,10.1,10.2,10.3]:self.sample(t,.8)
            self.n._on_sensor_health(SensorHealth(ceiling_valid=False))
            self.assertFalse(self.n._activation_ready(rospy.Time.now()))
            self.sample(10.4,.8);self.assertTrue(self.n._activation_ready(rospy.Time.now()))
        def test_click_restarts_gate_even_if_top_was_already_near(self):
            for t in [10,10.1,10.2,10.3]:self.sample(t,.8)
            op=OperatorCommand(mode=OperatorCommand.MODE_CEILING,enable_control=True)
            self.n._on_operator(op);self.assertFalse(self.n._activation_ready(rospy.Time.now()))
        def test_contact_single_frame_qualifies_without_median_or_dwell(self):
            self.n.state=S.STATE_ATTACH_CONTROL
            self.sample(10,.0561);self.assertFalse(self.n._attach_confirmed(rospy.Time.now()))
            self.sample(10.1,.056);self.assertTrue(self.n._attach_confirmed(rospy.Time.now()))
            self.sample(10.11,.06);self.assertTrue(self.n._attach_confirmed(rospy.Time.now()))
            self.clock=10.8;self.assertFalse(self.n._attach_confirmed(rospy.Time.now()))

        def test_hold_uses_exact_point_five_thrust(self):
            self.assertAlmostEqual(self.n._surface_hold_thrust(),.5)
            self.n.state=S.STATE_SURFACE_HOLD;self.sample(10,.05)
            status=self.n._build_status(rospy.Time.now(),.02)
            candidate=self.n._build_control_candidate(status)
            self.assertAlmostEqual(candidate.thrust_normalized,.5)
        def test_detach_captures_reference_and_requires_twenty_cm(self):
            self.n.state=S.STATE_SURFACE_HOLD;self.sample(10,.05)
            self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            self.assertAlmostEqual(self.n.detach_start_height_m,2.)
            self.sample(10.1,.11);self.odom(1.9)
            self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            for t in [10.2,10.3,10.4]:
                self.clock=t;self.odom(1.8);ready=self.n._detach_height_ready(rospy.Time.now())
            self.assertTrue(ready)
        def test_stale_height_and_fast_descent_block_handover(self):
            self.n.state=S.STATE_DETACH;self.n.detach_start_height_m=2.
            for t in [10,10.1,10.2]:
                self.clock=t;self.odom(1.8,-.5);self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            self.clock=12.;self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
        def test_repeated_timer_without_new_odom_does_not_confirm_descent(self):
            self.n.state=S.STATE_DETACH;self.n.detach_start_height_m=2.;self.odom(1.8)
            self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
            self.clock=10.3;self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))
        def test_height_controller_reduces_thrust_then_brakes_descent(self):
            self.n.detach_start_height_m=2.
            self.odom(2.,0);self.assertLess(-self.n._detach_thrust(.02),.45)
            self.odom(1.8,-.5);self.assertGreater(-self.n._detach_thrust(.02),.45)
            self.assertLessEqual(-self.n._detach_thrust(.02),.53)
        def test_detach_state_waits_for_height_then_recovers(self):
            self.n.state=S.STATE_SURFACE_HOLD;self.sample(10,.05)
            self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),"detach")
            for t in [10.1,10.2,10.3,10.4]:
                self.sample(t,.26);self.odom(1.9);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_DETACH)
            for t in [10.5,10.6,10.7,10.8]:
                self.sample(t,.26);self.odom(1.8);self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.n.recovery_hover_time_s=.2
            self.clock=11.01;self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_NORMAL_FLIGHT)
        def test_height_missing_and_timeout_latch_fault(self):
            for failure in ["height", "timeout"]:
                self.n.state=S.STATE_DETACH;self.n.state_entered_at=rospy.Time.from_sec(10)
                self.n.detach_start_height_m=2.;self.sample(10,.26)
                if failure=="height":self.odom(float("nan"))
                else:
                    self.clock=21.;self.sample(21.,.26);self.odom(2.)
                self.n._update_state_machine(rospy.Time.now())
                self.assertEqual(self.n.state,S.STATE_ABORT)
                self.assertTrue(self.n.detach_failed)
        def test_rpc_does_not_request_offboard_after_gate_is_lost(self):
            m=Manager.__new__(Manager);m.phase=Manager.ENTERING;m.selected_mode=OperatorCommand.MODE_CEILING
            m._requested_mode=lambda *a:OperatorCommand.MODE_CEILING
            m._preflight_ready=m._stream_ready=lambda *a:True;m._gated_wall_selected=lambda:False
            m._ceiling_takeover_ready=lambda *a:False;m.set_mode=mock.Mock()
            with mock.patch.object(rospy,"wait_for_service"),mock.patch.dict(Manager._send_mode_request.__globals__,kill_clear=lambda *a:True):
                m._send_mode_request("OFFBOARD")
            m.set_mode.assert_not_called()
        def test_front_mask_persists_after_release_and_blocks_wall(self):
            n=Terminal.__new__(Terminal);n.mode=OperatorCommand.MODE_STANDBY;n.detaching=False;n.was_offboard=False;n.flight_mode="POSCTL";n.front_sensor_masked=False
            with mock.patch.object(rospy,"set_param") as write:
                n._on_command(String(data="ceiling"))
                write.assert_called_with("/attachment/front_sensor_masked",True)
            self.assertTrue(n.front_sensor_masked)
            n._release_intent();n._on_command(String(data="wall"))
            self.assertTrue(n.front_sensor_masked);self.assertEqual(n.mode,OperatorCommand.MODE_STANDBY)
        def test_front_mask_only_restores_on_confirmed_handover(self):
            n=Terminal.__new__(Terminal);n.mode=OperatorCommand.MODE_CEILING;n.detaching=False;n.was_offboard=False;n.front_sensor_masked=True;n.front_mask_seen_offboard=False
            with mock.patch.object(rospy,"set_param") as write:
                n._on_state(State(connected=True,armed=True,mode="POSCTL"))
                self.assertTrue(n.front_sensor_masked);write.assert_not_called()
                n._on_state(State(connected=True,armed=True,mode="OFFBOARD"))
                n._on_state(State(connected=False,armed=True,mode="POSCTL"))
                self.assertTrue(n.front_sensor_masked);write.assert_not_called()
                n._on_state(State(connected=True,armed=True,mode="POSCTL"))
                self.assertFalse(n.front_sensor_masked);write.assert_called_with("/attachment/front_sensor_masked",False)
        def test_operator_restart_clears_front_mask(self):
            with mock.patch.object(rospy,"get_param",side_effect=lambda k,d=None:d),mock.patch.object(rospy,"set_param") as write,mock.patch.object(rospy,"Publisher"),mock.patch.object(rospy,"Subscriber"),mock.patch.object(rospy,"Timer"):
                n=Terminal()
            self.assertFalse(n.front_sensor_masked);write.assert_called_with("/attachment/front_sensor_masked",False)
        def test_manager_requires_fresh_activation_confirmation(self):
            m=Manager.__new__(Manager);m.ceiling_distance_gate_enabled=True;m.selected_mode=OperatorCommand.MODE_CEILING
            m.status_timeout_s=.5;m.ceiling_at=rospy.Time.now();m.ceiling=S(activation_ready=False)
            m.odom=self.n.odom;m.odom_at=rospy.Time.now();m.odom_timeout_s=.5;m.odom_twist_in_child_frame=True
            self.assertFalse(m._ceiling_takeover_ready(rospy.Time.now()))
            m.ceiling.activation_ready=True;self.assertTrue(m._ceiling_takeover_ready(rospy.Time.now()))
            self.clock=11.;self.assertFalse(m._ceiling_takeover_ready(rospy.Time.now()))
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_detach_height_velocity_cases():
    """Current-entry descent, sample-gated PI and DETACH-only 1.5 m boundary."""
    import math
    import unittest
    from unittest import mock
    import rospy
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget
    from px4_wall_ceiling_control.domain.ceiling_motion import CeilingMotionController, CeilingMotionSettings
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S
    motion = _ceiling_motion_cases()


    class DescentControllerTests(unittest.TestCase):
        def setUp(self):
            self.c=CeilingMotionController(CeilingMotionSettings())
            self.c.capture((0.,0.),0.,(0.,0.,1.),.52)
            self.c.vz_target=-.15

        def test_log_like_stall_accumulates_reduction_and_is_bounded(self):
            initial=self.c.vertical_pi(.039,1.,.30,.64)
            for _ in range(100):last=self.c.vertical_pi(.039,1.,.30,.64,.1)
            self.assertLess(last,initial-.10)
            self.assertAlmostEqual(self.c.vertical_integral,-.12)
            self.assertGreaterEqual(last,.30)

        def test_no_new_samples_or_long_gap_cannot_accumulate(self):
            for dt in (0.,0.,1.,2.,-1.):self.c.vertical_pi(.039,1.,.30,.64,dt)
            self.assertEqual(self.c.vertical_integral,0.)

        def test_saturation_stops_windup_and_fast_descent_unwinds(self):
            self.c.vertical_support=.31
            for _ in range(100):self.c.vertical_pi(0.,1.,.30,.64,.1)
            self.assertEqual(self.c.vertical_integral,0.)
            self.c.vertical_support=.52;self.c.vertical_integral=-.1
            thrust=self.c.vertical_pi(-.5,1.,.30,.64,.1)
            self.assertGreater(self.c.vertical_integral,-.1)
            self.assertGreater(thrust,.52-.1)

        def test_descent_slows_near_target_and_reverses_after_overshoot(self):
            self.assertEqual(self.c.descent_velocity(.4,.15,.5),-.15)
            self.assertAlmostEqual(self.c.descent_velocity(.01,.15,.5),-.005)
            self.assertEqual(self.c.descent_velocity(0.,.15,.5),0.)
            self.assertGreater(self.c.descent_velocity(-.02,.15,.5),0.)
            self.assertEqual(self.c.descent_velocity(-.05,.15,.5,allow_climb=False),0.)

        def test_overspeed_brake_overrides_negative_integral_and_preserves_limits(self):
            self.c.vertical_integral=-.12
            requested=self.c.vertical_pi(-.32,1.,.30,.64)
            thrust=self.c.descent_braking_thrust(requested,-.32,1.,.30,.64)
            self.assertAlmostEqual(thrust,.55)
            self.assertGreater(thrust,requested)
            self.assertEqual(self.c.vertical_integral,-.12)
            self.assertEqual(self.c.descent_braking_thrust(.40,-2.,.8,.30,.64),.64)
            self.assertEqual(self.c.descent_braking_thrust(.60,-.32,1.,.30,.64),.60)

        def test_brake_only_activates_above_twenty_two_cm_per_second_downward(self):
            for measured in (-.22,-.15,-.10,0.,.20):
                self.assertEqual(self.c.descent_braking_thrust(.40,measured,1.,.30,.64),.40)
            self.assertGreater(self.c.descent_braking_thrust(.40,-.221,1.,.30,.64),.52)

        def test_quick_entry_ramp_reaches_baseline_in_point_three_seconds(self):
            self.c.begin_detach_transition(.55,.52)
            self.assertEqual(self.c.detach_transition_thrust(.46,0.),.55)
            values=[self.c.detach_transition_thrust(.46,.05) for _ in range(6)]
            self.assertAlmostEqual(values[-1],.52)
            self.assertTrue(all(a>=b for a,b in zip([.55]+values,values)))
            self.assertTrue(all(abs(a-b)<=.00501 for a,b in zip([.55]+values,values)))
            self.assertTrue(self.c.detach_transition_active)
            first_pi=self.c.detach_transition_thrust(.46,.02)
            self.assertAlmostEqual(first_pi,.516)
            for _ in range(30):value=self.c.detach_transition_thrust(.46,.02)
            self.assertAlmostEqual(value,.46)
            self.assertFalse(self.c.detach_transition_active)

        def test_pauses_and_callback_gap_do_not_skip_the_ramp(self):
            self.c.begin_detach_transition(.55,.52)
            self.assertEqual(self.c.detach_transition_thrust(.46,5.,advance=False),.55)
            self.c.detach_transition_thrust(.46,5.)
            self.assertAlmostEqual(self.c.detach_transition_elapsed,.05)
            self.assertGreater(self.c.detach_transition_command,.52)

        def test_braking_is_not_delayed_by_pressure_reduction(self):
            self.c.begin_detach_transition(.55,.52)
            thrust=self.c.detach_transition_thrust(.60,.02,brake=True)
            self.assertGreaterEqual(thrust,.60)


    class DescentLifecycleTests(unittest.TestCase):
        def setUp(self):
            self.fx=motion.CeilingMotionLifecycleTests()
            self.fx.extra_params={'~detach_height_velocity_enabled':True,'~detach_fused_height_enabled':True,
                '~detach_drop_m':.4,'~detach_height_tolerance_m':.02,'~detach_height_hold_s':.3,
                '~detach_settled_speed_mps':.05,'~detach_max_drop_m':1.5}
            self.fx.setUp();self.addCleanup(self.fx.doCleanups)
            self.n=self.fx.n;self.fx.hold()

        def begin(self,drop=0.):
            self.fx.feed(distance=.055,drop=drop)
            self.n.detach_requested=True
            self.fx.feed(distance=.055,drop=drop)
            self.assertEqual(self.n.state,S.STATE_DETACH)

        def test_normal_descent_does_not_trigger_overspeed_brake(self):
            self.begin()
            for _ in range(20):self.applied()
            status=self.fx.feed(distance=.6,drop=.1,vz=-.15)
            self.assertLess(status.target_vertical_speed_mps,0.)
            self.assertNotIn('增加推力制动',status.reason)
            status=self.fx.feed(distance=.6,drop=.15,vz=-.20)
            self.assertLess(status.target_vertical_speed_mps,0.)
            self.assertNotIn('增加推力制动',status.reason)

        def test_fast_descent_brakes_smoothly_without_snapping_target_or_winding_integral(self):
            self.begin()
            for _ in range(20):self.applied()
            self.n.motion_controller.vertical_integral=-.12
            status=self.fx.feed(distance=.6,drop=.1,vz=-.32)
            support=self.n.motion_controller.vertical_support
            self.assertGreaterEqual(-status.thrust_body_z_normalized,support+.03-1e-6)
            self.assertLessEqual(-status.thrust_body_z_normalized,support+.12+1e-6)
            self.assertLess(status.target_vertical_speed_mps,0.)
            self.assertEqual(self.n.motion_controller.vertical_integral,-.12)
            self.assertIn('增加推力制动',status.reason)

        def test_recovery_overspeed_brake_preserves_xy_control_and_ownership(self):
            self.begin()
            for drop in (.1,.2,.3,.4):self.fx.feed(distance=.6,drop=drop)
            for _ in range(8):self.fx.feed(distance=.6,drop=.4)
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.n.motion_controller.vertical_integral=-.12
            status=self.fx.feed(distance=.6,drop=.45,vz=-.32,x=.15)
            self.assertGreater(-status.thrust_body_z_normalized,self.n.motion_controller.vertical_support)
            self.assertEqual(self.n.motion_controller.vertical_integral,-.12)
            self.assertTrue(status.keep_ownership)
            self.assertIn('增加推力制动',status.reason)

        def test_brake_threshold_below_down_speed_is_rejected(self):
            fx=motion.CeilingMotionLifecycleTests()
            fx.extra_params={'~detach_down_speed_mps':.15,'~detach_brake_speed_mps':.10}
            with self.assertRaises(ValueError):
                fx.setUp()
            fx.doCleanups()

        def test_detach_flip_pitch_parameter_bounds_and_signs(self):
            for valid_deg in (0., 1.5, -1.5, 5.0, -5.0):
                fx = motion.CeilingMotionLifecycleTests()
                fx.extra_params = {'~detach_flip_pitch_deg': valid_deg}
                fx.setUp()
                self.assertAlmostEqual(fx.n.motion_settings.detach_flip_pitch_deg, valid_deg)
                fx.doCleanups()
            for bad in (
                {'~detach_flip_pitch_deg': 5.1},
                {'~detach_flip_pitch_deg': -5.1},
                {'~detach_flip_pitch_tolerance_deg': 0.},
                {'~detach_flip_pitch_tolerance_deg': 6.0},
                {'~detach_flip_timeout_s': 0.},
                {'~detach_flip_timeout_s': 4.5, '~detach_timeout_s': 4.0},
            ):
                fx = motion.CeilingMotionLifecycleTests()
                fx.extra_params = bad
                with self.assertRaises(ValueError):
                    fx.setUp()
                fx.doCleanups()

        def applied(self,owner=1):
            target=AttitudeTarget(thrust=.47,orientation=Quaternion(w=1.))
            target.header.stamp=rospy.Time.now();self.n._on_ceiling_output(target)
            return self.fx.feed(distance=.055,owner=owner)

        def test_target_uses_detach_entry_not_hold_reference_and_does_not_drift(self):
            self.begin(.08)
            self.assertAlmostEqual(self.n.detach_start_height_m,-.08)
            for drop in (.1,.2,.3):status=self.fx.feed(distance=.6,drop=drop)
            self.assertAlmostEqual(status.detach_target_height_m,-.48,places=5)
            self.assertAlmostEqual(status.detach_target_drop_m,.4,places=5)
            self.assertAlmostEqual(self.n.detach_start_height_m,-.08)

        def test_height_and_slow_speed_must_hold_on_new_samples_before_recovery(self):
            self.begin()
            for drop in (.1,.2,.3,.4):self.fx.feed(distance=.6,drop=drop,vz=-.2)
            for _ in range(6):status=self.fx.feed(distance=.6,drop=.4,vz=-.2)
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertFalse(status.detach_height_ready)
            for _ in range(6):status=self.fx.feed(distance=.6,drop=.4,vz=0.)
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.assertTrue(status.detach_height_ready)
            self.assertAlmostEqual(self.n.motion_recovery_height,-.4)

        def test_timer_repeats_cannot_confirm_height(self):
            self.begin()
            for drop in (.1,.2,.3,.4):self.fx.feed(distance=.6,drop=drop)
            for _ in range(30):self.n._detach_height_ready(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertFalse(self.n._detach_height_ready(rospy.Time.now()))

        def test_no_forced_minimum_descent_close_to_target(self):
            self.begin()
            for _ in range(20):self.applied()
            for drop in (.1,.2,.3):self.fx.feed(distance=.6,drop=drop,vz=-.1)
            for _ in range(20):status=self.fx.feed(distance=.6,drop=.37,vz=-.1)
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertAlmostEqual(status.target_vertical_speed_mps,-.015,places=5)

        def test_over_1_5_metres_aborts_but_exact_boundary_does_not(self):
            self.begin()
            for drop in (.2,.4,.6,.8,1.,1.2,1.4,1.5):
                self.fx.feed(distance=.6,drop=drop,vz=-.15)
            self.assertEqual(self.n.state,S.STATE_DETACH)
            status=self.fx.feed(distance=.6,drop=1.501,vz=-.15)
            self.assertEqual(self.n.state,S.STATE_ABORT)
            self.assertTrue(status.detach_failed)
            self.assertIn('descent boundary exceeded',status.reason)

        def test_descent_boundary_is_not_checked_in_recovery(self):
            self.begin()
            self.n._enter_state(S.STATE_RECOVERY_HOVER,rospy.Time.now(),'test recovery')
            with mock.patch.object(self.n,'_height_feedback',return_value=-1.6), \
                 mock.patch.object(self.n,'_ceiling_recovery_ready',return_value=False):
                self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)

        def test_real_output_and_samples_required_for_pi_and_owner_loss_freezes_it(self):
            self.begin()
            for _ in range(8):self.fx.feed(distance=.055)
            self.assertEqual(self.n.motion_controller.vertical_integral,0.)
            for _ in range(35):self.applied()
            value=self.n.motion_controller.vertical_integral
            self.assertLess(value,-.01)
            for _ in range(8):self.applied(owner=0)
            self.assertEqual(self.n.motion_controller.vertical_integral,value)
            for _ in range(5):self.n._build_status(rospy.Time.now(),.02)
            self.assertEqual(self.n.motion_controller.vertical_integral,value)

        def test_abort_clears_integral_recovery_preserves_it(self):
            self.begin();self.n.motion_controller.vertical_integral=-.04
            self.n._enter_state(S.STATE_RECOVERY_HOVER,rospy.Time.now(),'test')
            self.assertEqual(self.n.motion_controller.vertical_integral,-.04)
            self.n._enter_state(S.STATE_ABORT,rospy.Time.now(),'test')
            self.assertEqual(self.n.motion_controller.vertical_integral,0.)

        def test_entry_is_continuous_at_hold_thrust_and_then_slews_to_pi(self):
            self.n.surface_hold_thrust=.55
            self.fx.feed(distance=.055,tilt=math.radians(1.5))
            self.n.detach_requested=True
            first=self.fx.feed(dt=.02,distance=.055,tilt=math.radians(1.5))
            self.assertAlmostEqual(-first.thrust_body_z_normalized,.55)
            self.assertEqual(self.n.motion_controller.vertical_integral,0.)
            baseline=self.n.motion_controller.detach_transition_baseline
            previous=.55
            for i in range(15):
                output=AttitudeTarget(thrust=previous,orientation=Quaternion(w=1.))
                output.header.stamp=rospy.Time.now();self.n._on_ceiling_output(output)
                rem_pitch=math.radians(max(0., 1.5 - .15*(i+1)))
                status=self.fx.feed(dt=.02,distance=.055,tilt=rem_pitch)
                current=-status.thrust_body_z_normalized
                self.assertLessEqual(current,previous+1e-6)
                self.assertLessEqual(previous-current,.00401)
                self.assertEqual(self.n.motion_controller.vertical_integral,0.)
                previous=current
            self.assertAlmostEqual(previous,baseline,places=5)
            self.assertEqual(status.target_vertical_speed_mps,0.)
            output=AttitudeTarget(thrust=previous,orientation=Quaternion(w=1.))
            output.header.stamp=rospy.Time.now();self.n._on_ceiling_output(output)
            status=self.fx.feed(dt=.02,distance=.055,tilt=0.)
            self.assertLess(status.target_vertical_speed_mps,0.)
            self.assertLessEqual(abs(-status.thrust_body_z_normalized-previous),.00401)

        def test_detach_overshoot_never_climbs_back_and_enters_recovery_at_settled_height(self):
            self.begin()
            for _ in range(20):self.applied()
            for drop in (.15,.30,.46):
                status=self.fx.feed(distance=.6,drop=drop,vz=-.08)
                self.assertLessEqual(status.target_vertical_speed_mps,0.)
            for _ in range(6):
                status=self.fx.feed(distance=.6,drop=.46,vz=0.)
                self.assertLessEqual(status.target_vertical_speed_mps,0.)
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            self.assertAlmostEqual(self.n.motion_recovery_height,-.46,places=5)

        def test_fresh_actual_output_is_used_for_ramp_entry(self):
            self.n.surface_hold_thrust=.55
            self.fx.feed(distance=.055)
            output=AttitudeTarget(thrust=.548,orientation=Quaternion(w=1.))
            output.header.stamp=rospy.Time.now();self.n._on_ceiling_output(output)
            self.n._enter_state(S.STATE_DETACH,rospy.Time.now(),'test fresh output')
            self.assertAlmostEqual(self.n.motion_controller.detach_transition_entry,.548)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_entry_ownership_cases():
    """Ceiling ownership handoff must not masquerade as a prestream dropout."""
    import unittest
    from unittest import mock

    import rospy
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus, OperatorCommand

    from test_wall import _manual_wall_approach_cases
    fixtures = _manual_wall_approach_cases()
    from test_wall import _flight_handover_cases
    Manager = _flight_handover_cases().Manager


    class CeilingEntryOwnershipTests(unittest.TestCase):
        def setUp(self):
            self.f = fixtures.ManualApproachTests()
            self.f.setUp()
            self.n = self.f.node
            n = self.n
            n.phase = Manager.ENTERING
            n.selected_mode = OperatorCommand.MODE_CEILING
            n._requested_mode.return_value = OperatorCommand.MODE_CEILING
            n.takeover_attempt = 4
            n.offboard_request = (4, OperatorCommand.MODE_CEILING, self.f.clock)
            n.flight.mode = 'OFFBOARD'
            n.flight.header.stamp = self.f.now
            n.owner = 1
            n.ceiling = CeilingAttachmentStatus(
                state=CeilingAttachmentStatus.STATE_CEILING_ARMED,
                enabled=True, candidate_valid=True, keep_ownership=True,
                acquire_request=True)
            n.ceiling.header.stamp = self.f.now
            n.ceiling_at = self.f.now

        def tick(self, dt=0):
            self.f.clock += dt
            self.f.tick()

        def assert_cancels(self):
            self.tick()
            self.assertEqual(self.n.phase, Manager.CANCELING_ENTRY)
            self.n.cancel_pub.publish.assert_called_once()

        def test_current_ceiling_owner_finishes_entry_without_cancel(self):
            self.tick()
            self.assertEqual(self.n.phase, Manager.ACTIVE)
            self.n.cancel_pub.publish.assert_not_called()

        def test_owner_wait_timeout_cancels_even_if_manager_saw_owner(self):
            for state in (CeilingAttachmentStatus.STATE_CEILING_ARMED,
                          CeilingAttachmentStatus.STATE_NORMAL_FLIGHT):
                with self.subTest(state=state):
                    self.n.phase = Manager.ACTIVE
                    self.n.acquire_timeout_s = 6.
                    self.n.completed = self.n.detach_seen = self.n.recovery_seen = self.n.fault_seen = False
                    self.n.phase_since = self.f.clock - self.n.acquire_timeout_s - .1
                    self.n.owner_seen = True
                    self.n.ceiling.state = state
                    self.n.cancel_pub.publish.reset_mock()
                    self.tick()
                    self.assertEqual(self.n.phase, Manager.CANCELING_ENTRY)
                    self.n.cancel_pub.publish.assert_called_once()
                    self.assertIsNone(self.n.offboard_request)

        def test_preentry_stream_still_requires_unowned_output(self):
            self.assertFalse(self.n._stream_ready(self.f.now))
            for phase in (Manager.PRESTREAM, Manager.IDLE, Manager.CANCELING_ENTRY):
                self.n.phase = phase
                self.assertFalse(self.n._entry_stream_ready(self.f.now, self.f.clock))

        def test_actual_logged_owner_before_manager_tick_order(self):
            # 2026-10-25: owner=1 arrived at 04.127, manager tick at 04.166.
            self.n.owner = 0
            self.n.flight.mode = 'POSCTL'
            self.n._request_mode = mock.Mock()
            self.tick()
            self.assertEqual(self.n.phase, Manager.ENTERING)
            self.n.flight.mode = 'OFFBOARD'
            self.n.owner = 1
            self.n.ceiling.state = CeilingAttachmentStatus.STATE_APPROACH
            self.tick(.051)
            self.assertEqual(self.n.phase, Manager.ACTIVE)
            self.n.cancel_pub.publish.assert_not_called()

        def test_owner_callback_before_status_has_only_bounded_grace(self):
            self.n.ceiling.state = CeilingAttachmentStatus.STATE_NORMAL_FLIGHT
            self.n.ceiling.candidate_valid = False
            self.tick()
            self.assertEqual(self.n.phase, Manager.ENTERING)
            self.n.ceiling.state = CeilingAttachmentStatus.STATE_APPROACH
            self.n.ceiling.candidate_valid = True
            self.tick(.02)
            self.assertEqual(self.n.phase, Manager.ACTIVE)
            self.n.cancel_pub.publish.assert_not_called()

        def test_owner_callback_before_offboard_has_only_bounded_grace(self):
            self.n.flight.mode = 'POSCTL'
            self.tick()
            self.assertEqual(self.n.phase, Manager.ENTERING)
            self.n.flight.mode = 'OFFBOARD'
            self.tick(.02)
            self.assertEqual(self.n.phase, Manager.ACTIVE)

        def test_unconfirmed_handoff_times_out(self):
            self.n.ceiling.candidate_valid = False
            self.tick()
            self.assertEqual(self.n.phase, Manager.ENTERING)
            self.tick(.13)
            self.assertEqual(self.n.phase, Manager.CANCELING_ENTRY)

        def test_other_owner_is_immediate_failure(self):
            self.n.owner = 2
            self.assert_cancels()

        def test_ceiling_owner_cannot_authorize_wall_request(self):
            self.n.selected_mode = OperatorCommand.MODE_WALL
            self.n._requested_mode.return_value = OperatorCommand.MODE_WALL
            self.n.offboard_request = (4, OperatorCommand.MODE_WALL, self.f.clock)
            self.assert_cancels()

        def test_absent_canceled_mismatched_or_expired_attempt_is_rejected(self):
            for request in (None, (3, OperatorCommand.MODE_CEILING, 100.),
                            (4, OperatorCommand.MODE_WALL, 100.),
                            (4, OperatorCommand.MODE_CEILING, 93.),
                            (4, OperatorCommand.MODE_CEILING, 101.)):
                with self.subTest(request=request):
                    self.setUp()
                    self.n.offboard_request = request
                    self.assert_cancels()

        def test_stale_or_missing_output_and_owner_have_no_grace(self):
            for name in ('output_at', 'owner_at'):
                for value in (None, rospy.Time.from_sec(8.)):
                    with self.subTest(name=name, value=value):
                        self.setUp()
                        setattr(self.n, name, value)
                        self.assert_cancels()

        def test_invalid_source_status_flight_or_candidate_never_authorizes(self):
            mutations = [
                lambda n: setattr(n, 'ceiling', None),
                lambda n: setattr(n, 'ceiling_at', rospy.Time.from_sec(8.)),
                lambda n: setattr(n.ceiling.header, 'stamp', rospy.Time.from_sec(8.)),
                lambda n: setattr(n.ceiling.header, 'stamp', rospy.Time.from_sec(11.)),
                lambda n: setattr(n.ceiling, 'enabled', False),
                lambda n: setattr(n.ceiling, 'candidate_valid', False),
                lambda n: setattr(n.ceiling, 'keep_ownership', False),
                lambda n: setattr(n.ceiling, 'fault_detected', True),
                lambda n: setattr(n.ceiling, 'detach_failed', True),
                lambda n: setattr(n.ceiling, 'approach_timed_out', True),
                lambda n: setattr(n.ceiling, 'abort_land_requested', True),
                lambda n: setattr(n.ceiling, 'state', CeilingAttachmentStatus.STATE_ABORT),
                lambda n: setattr(n.ceiling, 'state', CeilingAttachmentStatus.STATE_DETACH),
                lambda n: setattr(n.flight, 'armed', False),
                lambda n: setattr(n.flight, 'connected', False),
                lambda n: setattr(n.flight, 'mode', 'POSCTL'),
                lambda n: setattr(n, 'flight_at', rospy.Time.from_sec(8.)),
                lambda n: setattr(n.flight.header, 'stamp', rospy.Time.from_sec(8.)),
                lambda n: setattr(n.flight.header, 'stamp', rospy.Time.from_sec(11.)),
            ]
            for index, change in enumerate(mutations):
                with self.subTest(index=index):
                    self.setUp()
                    change(self.n)
                    with mock.patch.object(rospy.Time, 'now', return_value=self.f.now):
                        self.assertFalse(self.n._entry_stream_ready(self.f.now, self.f.clock))

        def test_sustained_output_mode_dropout_still_cancels(self):
            self.n.output_mode = 0
            self.tick()
            self.assertEqual(self.n.phase, Manager.ENTERING)
            self.tick(.13)
            self.assertEqual(self.n.phase, Manager.CANCELING_ENTRY)

        def test_operator_release_still_cancels(self):
            self.n._requested_mode.return_value = None
            self.assert_cancels()

        def test_hard_preflight_fault_still_cancels(self):
            self.n._preflight_ready.return_value = False
            self.assert_cancels()
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_fault_land_cases():
    """Stage faults and unavailable FCU links; all publishers/services are mocked."""
    import struct
    import unittest
    from unittest import mock
    import rospy
    from mavros_msgs.msg import Mavlink
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand as Op
    from px4_wall_ceiling_control.adapters.ceiling_failsafe import decode_failsafe_parameter
    fixtures = _ceiling_motion_cases()
    landing = _ceiling_hold_abort_cases()


    class FaultLandingTests(unittest.TestCase):
        def setUp(self):
            self.fx = fixtures.CeilingMotionLifecycleTests()
            self.fx.extra_params = {'~abort_land_on_fault': True}
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.fx.hold()
            self.n = self.fx.n

        def assert_landing(self):
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertTrue(self.n._landing_abort())
            self.assertTrue(self.n.abort_maneuver_id)

        def test_contact_fault_outranks_simultaneous_detach(self):
            self.n.detach_requested = True
            self.n._tilt_fault = lambda now: True
            status = self.fx.feed(distance=.055)
            self.assert_landing()
            self.assertTrue(status.abort_land_requested)
            self.assertFalse(status.hold_timed_out)

        def test_detach_and_recovery_abort_always_land(self):
            for state in (S.STATE_DETACH, S.STATE_RECOVERY_HOVER):
                with self.subTest(state=state):
                    self.n.state = state
                    self.n.flight_state.connected = False
                    self.n._update_state_machine(rospy.Time.now())
                    self.assert_landing()

        def test_any_abort_from_descent_or_recovery_latches_landing(self):
            for state in (S.STATE_DETACH, S.STATE_RECOVERY_HOVER):
                self.n.state = state
                self.n._enter_state(S.STATE_ABORT, rospy.Time.now(), 'stage timeout')
                self.assert_landing()
                status = self.n._build_status(rospy.Time.now(), .02)
                self.assertAlmostEqual(-status.thrust_body_z_normalized, self.n.motion_controller.vertical_support)
                self.assertLess(-status.thrust_body_z_normalized, self.n._surface_hold_thrust())
                identity = self.n.abort_maneuver_id
                self.n.detach_requested = True
                self.n._update_state_machine(rospy.Time.now())
                self.assertEqual(identity, self.n.abort_maneuver_id)

        def test_usb_disconnect_aborts_during_entry_and_ascent(self):
            for state, phase in ((S.STATE_NORMAL_FLIGHT, 'ENTERING'), (S.STATE_APPROACH, 'ACTIVE')):
                self.n.state, self.n.motion_manager_phase = state, phase
                self.n.flight_state.connected = False
                self.n._update_state_machine(rospy.Time.now())
                self.assert_landing()

        def test_stale_heartbeat_aborts_without_waiting_motion_timeout(self):
            self.n.state = S.STATE_APPROACH
            self.n.flight_state_received_at = rospy.Time.from_sec(self.fx.clock-2.)
            self.n._update_state_machine(rospy.Time.now())
            self.assert_landing()

        def packet(self, ratio=.4, stamp=1000, flags=1):
            raw = struct.pack('<QffffffffH', stamp, .1, .1, .1, ratio, .1, .1, .1, .1, flags)
            msg = Mavlink(msgid=230, sysid=1, compid=1, framing_status=1, len=len(raw))
            msg.header.stamp = rospy.Time.now()
            msg.payload64 = list(struct.unpack('<6Q', raw.ljust(48, b'\0')))
            return msg

        def test_first_bad_mag_report_aborts_and_good_report_cannot_cancel(self):
            self.n.ceiling_ekf_guard_enabled = True
            self.n.state = S.STATE_APPROACH
            self.n._on_ceiling_ekf_safety(self.packet(1.01))
            self.n._update_state_machine(rospy.Time.now())
            self.assert_landing()
            self.assertIn('磁', self.n.last_reason)
            identity = self.n.abort_maneuver_id
            self.n._on_ceiling_ekf_safety(self.packet(.2, 2000))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(identity, self.n.abort_maneuver_id)

        def test_bad_attitude_and_nan_mag_abort(self):
            for ratio, flags in ((.2, 0), (float('nan'), 1), (.2, 2049)):
                self.n.state = S.STATE_APPROACH
                self.n.ceiling_ekf_stamp = None
                self.n.ceiling_ekf_guard_enabled = True
                self.n._on_ceiling_ekf_safety(self.packet(ratio, flags=flags))
                self.n._update_state_machine(rospy.Time.now())
                self.assert_landing()

        def test_disabled_magnetic_ratio_reports_warning_without_aborting(self):
            self.n.ceiling_ekf_guard_enabled = True
            self.n.ceiling_mag_ratio_abort_enabled = False
            self.n.state = S.STATE_APPROACH
            with mock.patch.object(rospy, 'logwarn_throttle') as warning:
                for i, ratio in enumerate((1.27, -0.1, float('nan')), start=1):
                    self.n._on_ceiling_ekf_safety(self.packet(ratio, stamp=1000*i))
                    self.assertEqual(self.n.ceiling_ekf_fault, '')
                    self.assertEqual(self.n.motion_fatal, '')
                    self.assertEqual(self.n._ceiling_safety_fault(rospy.Time.now()), '')
                self.assertEqual(warning.call_count, 3)

        def test_disabled_magnetic_abort_still_aborts_on_attitude_and_accel_faults(self):
            for flags in (0, 2049):
                self.n.ceiling_ekf_guard_enabled = True
                self.n.ceiling_mag_ratio_abort_enabled = False
                self.n.ceiling_ekf_stamp = None
                self.n.state = S.STATE_APPROACH
                self.n._on_ceiling_ekf_safety(self.packet(1.27, flags=flags))
                self.assertIn('姿态无效或加速度异常', self.n.ceiling_ekf_fault)
                self.n._update_state_machine(rospy.Time.now())
                self.assert_landing()

        def test_disabled_magnetic_abort_does_not_disable_ekf_heartbeat_timeout(self):
            self.n.ceiling_ekf_guard_enabled = True
            self.n.ceiling_mag_ratio_abort_enabled = False
            self.n.state = S.STATE_APPROACH
            self.n.ceiling_ekf_at = None
            self.n._update_state_machine(rospy.Time.now())
            self.assert_landing()
            self.assertIn('反馈超时', self.n.last_reason)

        def test_wrong_sender_stale_future_and_replay_do_not_refresh_monitor(self):
            self.n._on_ceiling_ekf_safety(self.packet())
            initial = self.n.ceiling_ekf_at
            self.fx.clock += .1
            packets = []
            msg = self.packet(2., 2000); msg.sysid = 2; packets.append(msg)
            msg = self.packet(2., 2000); msg.header.stamp = rospy.Time.from_sec(self.fx.clock-3.); packets.append(msg)
            msg = self.packet(2., 2000); msg.header.stamp = rospy.Time.from_sec(self.fx.clock+1.); packets.append(msg)
            packets.append(self.packet(2., 1000))
            for msg in packets:
                self.n._on_ceiling_ekf_safety(msg)
            self.assertEqual(initial, self.n.ceiling_ekf_at)
            self.assertFalse(self.n.ceiling_ekf_fault)

        def test_missing_mag_telemetry_fails_closed(self):
            self.n.ceiling_ekf_guard_enabled = True
            self.n.state = S.STATE_APPROACH
            self.n._update_state_machine(rospy.Time.now())
            self.assert_landing()
            self.assertIn('反馈超时', self.n.last_reason)


    class DisconnectedLandingManagerTests(unittest.TestCase):
        def setUp(self):
            self.fx = landing.CeilingLandingManagerTests()
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.n = self.fx.n
            self.now = self.fx.now

        def test_disconnect_does_not_retire_intent_or_send_command(self):
            n = self.n
            n.flight.connected = False; n.flight.armed = False
            n._tick_ceiling_abort_land(self.now)
            self.assertEqual(n.phase, 'CEILING_LANDING')
            n._request_mode.assert_not_called(); n._reset.assert_not_called()
            n._send_mode_request('AUTO.LAND', attempt=3)
            n.set_mode.assert_not_called()
            n.flight.connected = True; n.flight.armed = True
            n._tick_ceiling_abort_land(self.now)
            n._request_mode.assert_called_once_with('AUTO.LAND')

        def test_px4_native_land_on_reconnect_needs_fresh_confirmation(self):
            n = self.n
            n.flight.connected = False
            n._tick_ceiling_abort_land(self.now)
            n.flight.connected = True; n.flight.mode = 'AUTO.LAND'
            n.flight.header.stamp = n.flight_at = rospy.Time.from_sec(10.2)
            n._tick_ceiling_abort_land(rospy.Time.from_sec(10.2))
            self.assertTrue(n.ceiling_land_confirmed)
            n._request_mode.assert_not_called()

        def test_entry_abort_can_request_land_from_initial_posctl(self):
            n = self.n
            n.phase = n.ENTERING; n.flight.mode = 'POSCTL'
            n._tick_ceiling_abort_land(self.now)
            n._request_mode.assert_called_once_with('AUTO.LAND')
            n._send_mode_request('AUTO.LAND', attempt=3)
            n.set_mode.assert_called_once()

        def test_entry_exception_ends_after_offboard_is_observed(self):
            n = self.n
            n.phase = n.ENTERING; n.flight.mode = 'POSCTL'
            n._tick_ceiling_abort_land(self.now)
            n.flight.mode = 'OFFBOARD'
            n._tick_ceiling_abort_land(self.now)
            n._request_mode.reset_mock()
            n.flight.mode = 'POSCTL'
            n._tick_ceiling_abort_land(self.now)
            n._request_mode.assert_not_called(); n._reset.assert_called_once()

        def test_unverified_or_stale_failsafe_blocks_ceiling_only(self):
            n = self.n
            n.ceiling_failsafe_guard_required = True
            self.assertIn('尚未核验', n._preflight_failure_reason(self.now, Op.MODE_CEILING))
            n.ceiling_failsafe_ready = True; n.ceiling_failsafe_at = rospy.Time.from_sec(8.)
            self.assertIn('尚未核验', n._preflight_failure_reason(self.now, Op.MODE_CEILING))

        def test_warning_only_unverified_audit_does_not_hide_other_preflight_failures(self):
            n = self.n
            n.ceiling_failsafe_guard_required = True
            n.ceiling_failsafe_unverified_warning_only = True
            n.ceiling_failsafe_ready = False
            n._incline_intent = lambda: False
            n.enabled = False
            with mock.patch.object(rospy, 'logwarn_throttle') as warning:
                self.assertEqual(n._preflight_failure_reason(self.now, Op.MODE_CEILING), 'flight mode handover disabled')
                warning.assert_called_once()
            self.assertFalse(n.ceiling_failsafe_ready)

        def test_warning_only_stale_audit_still_rejects_disconnected_fcu(self):
            n = self.n
            n.ceiling_failsafe_guard_required = True
            n.ceiling_failsafe_unverified_warning_only = True
            n.ceiling_failsafe_ready = True
            n.ceiling_failsafe_at = self.now-rospy.Duration(2.)
            n._incline_intent = lambda: False
            n.enabled = True
            n.flight.connected = False
            n.flight_at = self.now
            n.state_timeout_s = 1.5
            with mock.patch.object(rospy, 'logwarn_throttle'):
                self.assertEqual(n._preflight_failure_reason(self.now, Op.MODE_CEILING), 'MAVROS disconnected')


    class FailsafeWireTests(unittest.TestCase):
        def packet(self, name, value, kind):
            raw = struct.pack('<i' if kind == 6 else '<f', value) + struct.pack('<HH', 20, 1) + name.encode().ljust(16,b'\0') + bytes([kind])
            msg = Mavlink(msgid=22, sysid=1, compid=1, framing_status=1, len=25)
            msg.payload64 = list(struct.unpack('<4Q', raw.ljust(32,b'\0')))
            return msg

        def test_int_and_float_values_decode_only_expected_names_types_and_sender(self):
            for name, value, kind in (('COM_OBL_RC_ACT',4,6), ('COM_OF_LOSS_T',.2,9), ('COM_OBL_ACT',0,6)):
                msg = self.packet(name,value,kind)
                actual = decode_failsafe_parameter(msg,1,1)
                self.assertEqual(actual[0],name); self.assertAlmostEqual(actual[1],value)
                msg.compid = 2
                self.assertIsNone(decode_failsafe_parameter(msg,1,1))
            self.assertIsNone(decode_failsafe_parameter(self.packet('COM_OBL_RC_ACT',4.,9),1,1))
            self.assertIsNone(decode_failsafe_parameter(self.packet('COM_OF_LOSS_T',float('nan'),9),1,1))


    class GroundFailsafeGuardTests(unittest.TestCase):
        def setUp(self):
            import importlib.util
            from pathlib import Path
            import threading
            path = Path(__file__).resolve().parents[1]/'scripts/02operator/ceiling_failsafe_guard_node.py'
            spec = importlib.util.spec_from_file_location('guard_test_module', str(path))
            module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
            self.n = module.CeilingFailsafeGuard.__new__(module.CeilingFailsafeGuard)
            n = self.n
            clock = mock.patch.object(rospy.Time, 'now', return_value=rospy.Time.from_sec(10.))
            clock.start(); self.addCleanup(clock.stop)
            n.lock = threading.RLock(); n.epoch = 1; n.verified = False
            n.state = mock.Mock(armed=False)
            n.connected = mock.Mock(return_value=True)
            n.transport = mock.Mock()
            n.modern_px4 = mock.Mock(return_value=True)
            n.transport._exchange.side_effect = lambda name: {'COM_OBL_RC_ACT':4, 'COM_OF_LOSS_T':2.0, 'COM_OBL_ACT':0}[name]

        def run_once(self):
            with mock.patch.object(rospy, 'is_shutdown', side_effect=[False, True]), mock.patch.object(rospy, 'Rate'), mock.patch.object(rospy, 'logwarn_throttle'):
                self.n.audit_loop()

        def test_ground_setup_readback_required_for_ready(self):
            n = self.n
            values = {'COM_OBL_RC_ACT':0, 'COM_OF_LOSS_T':1., 'COM_OBL_ACT':1}
            n.transport._exchange.side_effect = lambda name: values[name]
            n.transport._publish.side_effect = lambda name,value: values.update({name:value})
            self.run_once()
            self.assertTrue(n.verified)
            self.assertEqual(n.transport._publish.call_count,3)
            self.assertEqual(n.transport._exchange.call_count,6)

        def test_warning_only_status_keeps_failed_audit_unverified(self):
            import json
            n = self.n
            n.unverified_warning_only = True
            n.transport._exchange.side_effect = RuntimeError('readback timeout')
            self.run_once()
            n.ready = mock.Mock(); n.detail = mock.Mock(); n.status = mock.Mock()
            n.publish(None)
            payload = json.loads(n.status.publish.call_args.args[0].data)
            self.assertTrue(payload['unverified_warning_only'])
            self.assertFalse(payload['verified'])
            self.assertFalse(n.ready.publish.call_args.args[0].data)

        def test_armed_or_disconnected_never_writes(self):
            for armed, connected in ((True,True),(False,False)):
                n = self.n; n.state.armed = armed; n.connected.return_value = connected
                self.run_once()
            n.transport._exchange.assert_not_called(); n.transport._publish.assert_not_called()
            self.assertFalse(n.verified)

        def test_failed_readback_blocks_acquisition(self):
            self.n.transport._exchange.return_value = 0
            self.n.transport._exchange.side_effect = None
            self.run_once()
            self.assertFalse(self.n.verified)
            self.assertIn('mismatch', self.n.reason)

        def test_unknown_or_old_firmware_cannot_skip_missing_legacy_parameter(self):
            n = self.n
            n.modern_px4.return_value = False
            n.transport._exchange.side_effect = lambda name: (_ for _ in ()).throw(RuntimeError('timeout')) if name=='COM_OBL_ACT' else {'COM_OBL_RC_ACT':4, 'COM_OF_LOSS_T':2.0}[name]
            self.run_once(); self.assertFalse(n.verified)
            n.modern_px4.return_value = True
            self.run_once(); self.assertTrue(n.verified)

        def test_arm_during_parameter_reads_prevents_writes(self):
            n = self.n
            def read(name):
                n.state.armed = True
                return 0
            n.transport._exchange.side_effect = read
            self.run_once()
            n.transport._publish.assert_not_called()
            self.assertFalse(n.verified)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_flow_ascent_cases():
    """Estimated ascent and handoff to physical upward lidar at contact."""
    import sys
    from pathlib import Path
    import unittest

    import rospy
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as Status

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    lifecycle = _ceiling_motion_cases()


    class TopLidarAscentTests(unittest.TestCase):
        def setUp(self):
            self.flight = lifecycle.CeilingMotionLifecycleTests(methodName='runTest')
            self.flight.extra_params = {'~wall_contact_distance_m': .067,
                                        '~abort_land_on_fault': True}
            self.flight.setUp()
            self.addCleanup(self.flight.doCleanups)
            self.node = self.flight.n

        def take_over(self):
            for _ in range(14):
                self.flight.feed(distance=.6, flow_distance=2.)
            self.flight.mode = 'OFFBOARD'
            for _ in range(2):
                self.flight.feed(distance=.6, flow_distance=2.)
            self.assertEqual(self.node.state, Status.STATE_APPROACH)

        def test_measured_contact_passes_when_downward_estimate_would_miss(self):
            self.take_over()
            distance = self.node._compressed_target_distance()
            status = self.flight.feed(distance=distance, flow_distance=2.1)
            self.assertAlmostEqual(status.ceiling_distance_raw_m, distance)
            self.assertEqual(self.node.state, Status.STATE_SURFACE_HOLD)
            self.assertFalse(self.node._flow_approach_active())
            status = self.flight.feed(distance=distance, flow_distance=4.)
            self.assertAlmostEqual(status.ceiling_distance_raw_m, distance)
            self.assertEqual(self.node.state, Status.STATE_SURFACE_HOLD)

        def test_downward_range_cannot_trip_contact_gate(self):
            self.take_over()
            for step in range(1, 12):
                status = self.flight.feed(distance=.1, flow_distance=2. + .05 * step)
            self.assertAlmostEqual(status.ceiling_distance_raw_m, .1)
            self.assertEqual(self.node.state, Status.STATE_APPROACH)

        def test_missing_top_sample_keeps_approach_using_downward_range(self):
            self.take_over()
            status = self.flight.feed(distance=255., flow_distance=2.1)
            self.assertFalse(status.range_fresh)
            self.assertGreater(self.node._closed_loop_approach_velocity(rospy.Time.now()), 0.)
            for _ in range(30):
                status = self.flight.feed(distance=255., flow_distance=2.1)
            self.assertFalse(status.range_fresh)
            self.assertEqual(self.node.state, Status.STATE_APPROACH)

        def test_hold_uses_top_range_loss_watchdog_without_flow_fallback(self):
            self.take_over()
            self.flight.feed(distance=.054, flow_distance=2.1)
            self.assertEqual(self.node.state, Status.STATE_SURFACE_HOLD)
            for _ in range(25):
                self.flight.feed(distance=255., flow_distance=2.1)
            self.assertEqual(self.node.state, Status.STATE_ABORT)
            self.assertIn('ceiling lidar range lost', self.node.last_reason)

        def test_total_ascent_deadline_still_applies(self):
            self.take_over()
            self.node.approach_budget_s = .3
            for _ in range(5):
                self.flight.feed(distance=.6, flow_distance=2.)
            self.assertEqual(self.node.state, Status.STATE_ABORT)
            self.assertIn('time budget', self.node.last_reason)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_fused_height_cases():
    """Fused ENU height owns normal ceiling descent; pressure is diagnostic only."""
    import unittest
    import rospy
    from mavros_msgs.msg import EstimatorStatus
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, CeilingRcAssist
    motion = _ceiling_motion_cases()
    consent = _ceiling_ch12_handover_cases()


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
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_hold_abort_cases():
    """Ceiling HOLD watchdog and PX4 landing handoff; no live flight commands."""
    import copy
    from types import SimpleNamespace
    import unittest
    from unittest import mock

    import rospy
    from mavros_msgs.msg import State
    from std_msgs.msg import Bool
    from px4_wall_ceiling_control.msg import (
        CeilingAttachmentStatus as S, OperatorCommand as Op,
    )
    motion_fixtures = _ceiling_motion_cases()
    from test_wall import _flight_handover_cases
    Manager = _flight_handover_cases().Manager


    def at(value):
        return rospy.Time.from_sec(value)


    class HoldWatchdogTests(unittest.TestCase):
        def setUp(self):
            self.fx = motion_fixtures.CeilingMotionLifecycleTests()
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.fx.hold()
            self.n = self.fx.n
            self.fx.clock = self.n.state_entered_at.to_sec()

        def expire(self):
            return self.fx.feed(dt=5.001, distance=.055)

        def test_strict_five_second_boundary_and_landing_request(self):
            status = self.fx.feed(dt=5., distance=.055)
            self.assertEqual(status.state, S.STATE_SURFACE_HOLD)
            status = self.fx.feed(dt=.001, distance=.055)
            self.assertEqual(status.state, S.STATE_ABORT)
            self.assertTrue(status.hold_timed_out)
            self.assertTrue(status.abort_land_requested)
            self.assertTrue(status.abort_maneuver_id)
            self.assertTrue(status.keep_ownership)
            self.assertTrue(status.candidate_valid)
            self.assertAlmostEqual(-status.thrust_body_z_normalized, .55)
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))

        def test_normal_detach_accepted_on_deadline_tick_has_priority(self):
            self.n.detach_requested = True
            status = self.expire()
            self.assertEqual(status.state, S.STATE_DETACH)
            self.assertFalse(status.abort_land_requested)
            status = self.fx.feed(dt=5.1, distance=.6)
            self.assertEqual(status.state, S.STATE_DETACH)
            self.assertFalse(status.hold_timed_out)

        def test_missing_range_cannot_pause_hold_watchdog(self):
            status = self.fx.feed(dt=5.001, distance=255.)
            self.assertFalse(status.range_fresh)
            self.assertEqual(status.state, S.STATE_ABORT)
            self.assertTrue(status.abort_land_requested)

        def test_abort_latches_despite_cancel_detach_or_motion_fault(self):
            status = self.expire(); identity = status.abort_maneuver_id
            self.n.detach_requested = True
            self.n.motion_fatal = 'flow fault'
            self.n._on_operator(Op(mode=Op.MODE_STANDBY, enable_control=False))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertEqual(self.n.abort_maneuver_id, identity)
            self.assertTrue(self.n.rearm_required)

        def test_only_actual_mode_feedback_releases_offboard_output(self):
            self.expire()
            self.assertTrue(self.n._build_status(rospy.Time.now(), .02).keep_ownership)
            self.fx.mode = 'AUTO.LAND'
            status = self.fx.feed(distance=.6)
            self.assertEqual(status.state, S.STATE_ABORT)
            self.assertFalse(status.keep_ownership)
            self.assertFalse(status.candidate_valid)
            self.assertTrue(status.abort_land_requested)

        def test_fresh_disarm_resets_abort_before_neutral_intent(self):
            self.expire()
            self.n._on_operator(Op(mode=Op.MODE_CEILING, enable_control=True))
            abort_time = self.n.state_entered_at
            fault = self.n.last_reason
            st = State(connected=True, armed=False, mode='AUTO.LAND')
            st.header.stamp = abort_time
            self.fx.clock += .01
            self.n._on_state(st)
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_ABORT)

            self.fx.clock += .01
            st = State(connected=True, armed=False, mode='AUTO.LAND')
            st.header.stamp = rospy.Time.now()
            self.n._on_state(st)
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.assertIn(fault, self.n.last_reason)
            self.assertFalse(self.n.hold_timed_out)
            self.n._update_state_machine(rospy.Time.now())
            self.assertTrue(self.n.rearm_required)
            self.assertFalse(self.n._build_status(rospy.Time.now(), .02).activation_ready)

            self.n._on_operator(Op(mode=Op.MODE_STANDBY, enable_control=False))
            self.n._update_state_machine(rospy.Time.now())
            self.assertFalse(self.n.rearm_required)

        def test_ordinary_abort_keeps_original_support_without_release_or_landing(self):
            # A former FAULT must retain the captured support (0.53), bounded XY
            # correction and POSCTL acknowledgment, rather than the HOLD landing path.
            self.fx.clock = self.n.previous_update_at.to_sec()
            self.n._enter_state(S.STATE_ABORT, rospy.Time.now(), 'ordinary feedback fault')
            for _ in range(5):
                status = self.fx.feed(x=.20, distance=.6)
            self.assertEqual(status.state_name, 'ABORT')
            self.assertFalse(status.abort_land_requested)
            self.assertEqual(status.abort_maneuver_id, '')
            self.assertTrue(status.keep_ownership)
            self.assertGreater(-status.thrust_body_z_normalized, .52)
            self.assertNotEqual(self.n.motion_controller.horizontal.acceleration, (0., 0.), (self.n.motion_ready, self.n.motion_fatal, self.n.motion_controller.xy, self.n.motion_controller.horizontal.target, self.n.motion_reason))
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))
            candidate = self.n.control_candidate_publisher.publish.call_args.args[0]
            self.assertFalse(candidate.ceiling_abort_land_requested)
            self.fx.mode = 'POSCTL'
            self.assertEqual(self.fx.feed(distance=.6).state, S.STATE_NORMAL_FLIGHT)

        def test_landing_subtype_travels_with_control_candidate(self):
            self.expire()
            candidate = self.n.control_candidate_publisher.publish.call_args.args[0]
            self.assertEqual(candidate.control_phase, S.STATE_ABORT)
            self.assertTrue(candidate.ceiling_abort_land_requested)


    class CeilingLandingManagerTests(unittest.TestCase):
        def setUp(self):
            self.now = at(10.)
            patch = mock.patch.object(rospy.Time, 'now', return_value=self.now)
            patch.start(); self.addCleanup(patch.stop)
            patch = mock.patch.dict(Manager._ceiling_abort_land_live.__globals__, kill_clear=lambda *a: True)
            patch.start(); self.addCleanup(patch.stop)
            patch = mock.patch.object(rospy, 'wait_for_service')
            patch.start(); self.addCleanup(patch.stop)
            n = self.n = Manager.__new__(Manager)
            n.phase = n.ACTIVE; n.phase_reason = ''
            n.selected_mode = Op.MODE_CEILING; n.takeover_attempt = 3
            n.status_timeout_s = n.state_timeout_s = 1.
            n.ceiling = S(state=S.STATE_ABORT, abort_land_requested=True, hold_timed_out=True,
                          abort_maneuver_id='ceiling-abort-test', reason='HOLD timeout')
            n.ceiling.header.stamp = n.ceiling_at = self.now
            n.flight = State(connected=True, armed=True, mode='OFFBOARD')
            n.flight.header.stamp = n.flight_at = self.now
            n.rc_takeover_requested = False
            n.prestream_pub = mock.Mock(); n.phase_pub = mock.Mock(); n.phase_reason_pub = mock.Mock()
            n._request_mode = mock.Mock()
            n.request_in_flight = False
            n.set_mode = mock.Mock(return_value=SimpleNamespace(mode_sent=True))
            n._reset = mock.Mock(side_effect=lambda **kw: n._set_phase(n.LOCKED))

        def test_abort_immediately_requests_land_without_baro_flow_or_recovery_gate(self):
            n = self.n
            n._handover_ready = mock.Mock(side_effect=AssertionError('must not wait for POSCTL'))
            n._ceiling_baro_handover_ready = mock.Mock(side_effect=AssertionError('must not wait for baro'))
            self.assertTrue(n._tick_ceiling_abort_land(self.now))
            self.assertEqual(n.phase, 'CEILING_LANDING')
            n._request_mode.assert_called_once_with('AUTO.LAND')
            n._send_mode_request('AUTO.LAND', attempt=3)
            self.assertEqual(n.set_mode.call_args.args[0].custom_mode, 'AUTO.LAND')
            self.assertFalse(n.ceiling_land_confirmed)

        def test_landing_has_priority_over_normal_completion(self):
            n = self.n
            n._publish_range_handover_readiness = mock.Mock()
            n._tick_rc_takeover_manager = mock.Mock(return_value=False)
            n._observe_completion = mock.Mock(side_effect=AssertionError('must not run normal handback'))
            n._on_timer(None)
            n._request_mode.assert_called_once_with('AUTO.LAND')

        def test_service_success_needs_new_actual_auto_land_feedback(self):
            n = self.n; n._tick_ceiling_abort_land(self.now)
            n._send_mode_request('AUTO.LAND', attempt=3)
            n.flight.mode = 'AUTO.LAND'
            n._tick_ceiling_abort_land(self.now)
            self.assertFalse(n.ceiling_land_confirmed)
            n.flight.header.stamp = n.flight_at = at(10.1)
            n._tick_ceiling_abort_land(at(10.1))
            self.assertTrue(n.ceiling_land_confirmed)

        def test_rejection_can_retry(self):
            n = self.n; n._tick_ceiling_abort_land(self.now)
            n.set_mode.return_value.mode_sent = False
            n._send_mode_request('AUTO.LAND', attempt=3)
            n.set_mode.return_value.mode_sent = True
            n._send_mode_request('AUTO.LAND', attempt=3)
            self.assertEqual(n.set_mode.call_count, 2)
            self.assertFalse(n.ceiling_land_confirmed)

        def test_worker_rechecks_attempt_and_identity_after_service_wait(self):
            n = self.n; n._tick_ceiling_abort_land(self.now)
            n._send_mode_request('AUTO.LAND', attempt=2)
            n.set_mode.assert_not_called()
            with mock.patch.object(rospy, 'wait_for_service', side_effect=lambda *a, **kw: setattr(n.ceiling, 'abort_maneuver_id', 'another-flight')):
                n._send_mode_request('AUTO.LAND', attempt=3)
            n.set_mode.assert_not_called()

        def test_manual_mode_change_stops_requests_and_retires_abort(self):
            n = self.n; n._tick_ceiling_abort_land(self.now)
            n._request_mode.reset_mock(); n.flight.mode = 'POSCTL'
            n._tick_ceiling_abort_land(self.now)
            n._request_mode.assert_not_called(); n._reset.assert_called_once()
            n.phase = n.ACTIVE
            self.assertFalse(n._tick_ceiling_abort_land(self.now))

        def test_stale_or_missing_identity_cannot_start_landing(self):
            n = self.n
            for field, value in [('stamp', at(8.)), ('identity', '')]:
                n.ceiling.header.stamp = self.now; n.ceiling.abort_maneuver_id = 'ceiling-abort-test'
                if field == 'stamp': n.ceiling.header.stamp = value
                else: n.ceiling.abort_maneuver_id = value
                self.assertFalse(n._tick_ceiling_abort_land(self.now))
            n._request_mode.assert_not_called()

        def test_disarm_rc_override_or_manual_mode_cannot_send_land(self):
            n = self.n; n._tick_ceiling_abort_land(self.now)
            for field, value in [('armed', False), ('mode', 'POSCTL')]:
                before = getattr(n.flight, field); setattr(n.flight, field, value)
                n._send_mode_request('AUTO.LAND', attempt=3)
                setattr(n.flight, field, before)
            n.rc_takeover_requested = True
            n._send_mode_request('AUTO.LAND', attempt=3)
            n.set_mode.assert_not_called()


        def test_ordinary_abort_cannot_start_land_even_with_identity(self):
            n = self.n
            n.ceiling.abort_land_requested = False
            n.ceiling.hold_timed_out = False
            self.assertFalse(n._tick_ceiling_abort_land(self.now))
            n._request_mode.assert_not_called()
            n.ceiling.motion_control_enabled = True
            self.assertTrue(n._ceiling_approach_timeout_requested(self.now))
            n.ceiling.abort_land_requested = True
            self.assertFalse(n._ceiling_approach_timeout_requested(self.now))


    class AbortOutputReleaseTests(unittest.TestCase):
        def test_abort_release_retires_only_current_attempt(self):
            fixture = motion_fixtures.CeilingFinalOutputTests(); fixture.setUp(); self.addCleanup(fixture.doCleanups)
            n, candidate = fixture.n, fixture.c
            n._on_ceiling_candidate(candidate)
            release = copy.deepcopy(candidate)
            release.header.stamp = at(10.01)
            release.control_sequence += 1; release.control_phase = S.STATE_ABORT
            release.ceiling_abort_land_requested = True
            release.keep_ownership = False; release.valid = False
            with mock.patch.object(rospy.Time, 'now', return_value=at(10.01)):
                n._on_ceiling_candidate(release)
            self.assertIs(n.ceiling_candidate, release)
            self.assertIn(candidate.maneuver_id, n.ceiling_retired_maneuvers)


        def test_ordinary_abort_cannot_release_current_output_attempt(self):
            fixture = motion_fixtures.CeilingFinalOutputTests(); fixture.setUp(); self.addCleanup(fixture.doCleanups)
            n, candidate = fixture.n, fixture.c
            n._on_ceiling_candidate(candidate)
            release = copy.deepcopy(candidate)
            release.header.stamp = at(10.01)
            release.control_sequence += 1; release.control_phase = S.STATE_ABORT
            release.keep_ownership = False; release.valid = False
            release.ceiling_abort_land_requested = False
            with mock.patch.object(rospy.Time, 'now', return_value=at(10.01)):
                n._on_ceiling_candidate(release)
            self.assertIs(n.ceiling_candidate, candidate)
            self.assertNotIn(candidate.maneuver_id, n.ceiling_retired_maneuvers)

        def test_final_envelope_uses_atomic_abort_subtype(self):
            for landing in (False, True):
                fixture = motion_fixtures.CeilingFinalOutputTests(); fixture.setUp(); self.addCleanup(fixture.doCleanups)
                n, candidate = fixture.n, fixture.c
                candidate.control_phase = S.STATE_ABORT
                candidate.ceiling_abort_land_requested = landing
                n._on_ceiling_candidate(candidate)
                # Conflicting status cannot change the envelope of this candidate.
                n.ceiling_status = S(state=S.STATE_ABORT, abort_land_requested=not landing)
                with mock.patch.dict(n._publish_candidate.__globals__,
                        limit_ceiling_attitude=mock.Mock(return_value=(0., 0., 0., 1.))) as namespace:
                    n._publish_candidate(fixture.now, candidate)
                    self.assertEqual(namespace['limit_ceiling_attitude'].call_args.args[-1], landing)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_hold_link_guard_cases():
    """Indefinite operator HOLD and observed detach-command failure boundaries."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import json
    import unittest
    from unittest import mock
    import rospy
    from std_msgs.msg import Bool
    from mavros_msgs.msg import State
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand as Op
    motion = _ceiling_motion_cases()
    landing = _ceiling_hold_abort_cases()
    guard_fixtures = _ceiling_fault_land_cases()


    class ExplicitHoldTests(unittest.TestCase):
        def setUp(self):
            self.fx = motion.CeilingMotionLifecycleTests(methodName='runTest')
            self.fx.extra_params = {'~hold_timeout_s': 0., '~hold_require_explicit_detach': True, '~abort_land_on_fault': True}
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.fx.hold(); self.n = self.fx.n

        def test_hold_has_no_five_second_deadline(self):
            for _ in range(1200):
                s = self.fx.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.assertGreater(s.hold_elapsed_s, 100.)
            self.assertEqual(s.hold_timeout_s, 0.)
            self.assertFalse(s.hold_timed_out)
            self.assertFalse(s.abort_land_requested)

        def test_explicit_detach_after_long_hold_uses_normal_path(self):
            for _ in range(80): self.fx.feed(distance=.055)
            self.n._on_detach(Bool(data=True))
            s = self.fx.feed(distance=.055)
            self.assertEqual(s.state, S.STATE_DETACH)
            self.assertFalse(s.abort_land_requested)
            self.fx.feed(distance=.6, drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)

        def test_recovery_uses_fused_feedback_without_requiring_fresh_top_range(self):
            self.n._on_detach(Bool(data=True))
            self.fx.feed(distance=.055)
            self.fx.feed(distance=.6, drop=.51)
            for _ in range(10):
                status = self.fx.feed(distance=255., drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.assertFalse(status.range_fresh)
            self.assertTrue(status.recovery_ready)
            self.assertFalse(status.abort_land_requested)

        def test_command_feedback_loss_aborts_instead_of_starting_normal_detach(self):
            self.n.operator_received_at = rospy.Time.from_sec(self.fx.clock-1.)
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertTrue(self.n._landing_abort())
            self.assertIn('指令反馈失效', self.n.last_reason)

        def test_cancel_during_hold_is_an_abort_not_normal_detach(self):
            self.n._on_operator(Op(mode=Op.MODE_STANDBY, enable_control=False))
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertTrue(self.n._landing_abort())

        def test_delayed_or_duplicate_detach_cannot_arm_a_future_hold(self):
            self.n.state = S.STATE_DETACH
            self.n._on_detach(Bool(data=True))
            self.assertFalse(self.n.detach_requested)

        def test_safety_fault_still_outranks_detach(self):
            self.n._on_detach(Bool(data=True))
            self.n._tilt_fault = lambda now: True
            self.fx.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertTrue(self.n._landing_abort())


    class HoldManagerWatchdogTests(unittest.TestCase):
        def setUp(self):
            self.fx = landing.CeilingLandingManagerTests(methodName='runTest')
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.n = n = self.fx.n
            self.clock = 10.
            patch = mock.patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.clock))
            patch.start(); self.addCleanup(patch.stop)
            n.ceiling_explicit_detach = True
            n.operator_timeout_s = n.status_timeout_s = .5
            n.ceiling = S(state=S.STATE_SURFACE_HOLD)
            n.cancel_pub = mock.Mock()
            n.operator = Op(mode=Op.MODE_CEILING, enable_control=True, source='terminal', reason='terminal request')
            self.refresh()

        def refresh(self):
            now=rospy.Time.now()
            self.n.ceiling.header.stamp=self.n.ceiling_at=now
            self.n.operator.header.stamp=self.n.operator_at=now
            self.n.flight.header.stamp=self.n.flight_at=now
            return now

        def test_healthy_hold_does_not_create_landing_request(self):
            for _ in range(30):
                self.clock += 1.
                self.assertFalse(self.n._ceiling_hold_command_fault(self.refresh()))
            self.n._request_mode.assert_not_called()

        def test_missing_detach_pulse_detected_from_persistent_operator_intent(self):
            n=self.n;n.operator.reason='detach pending'
            self.assertFalse(n._ceiling_hold_command_fault(self.refresh()))
            self.clock += .9; self.assertFalse(n._ceiling_hold_command_fault(self.refresh()))
            self.clock += .11; now=self.refresh()
            reason=n._ceiling_hold_command_fault(now)
            self.assertIn('未进入DETACH',reason)
            self.assertTrue(n._tick_ceiling_abort_land(now,reason))
            self.assertEqual(n.phase,'CEILING_LANDING')
            n._request_mode.assert_called_once_with('AUTO.LAND')
            n._send_mode_request('AUTO.LAND',attempt=3)
            self.assertEqual(n.set_mode.call_args.args[0].custom_mode,'AUTO.LAND')
            n.cancel_pub.publish.assert_called_once()
            self.assertFalse(n.ceiling_land_confirmed)

        def test_detach_feedback_clears_the_ack_watchdog(self):
            self.n.operator.reason='detach pending'
            self.n._ceiling_hold_command_fault(self.refresh())
            self.clock += 2.;self.n.ceiling.state=S.STATE_DETACH
            self.assertFalse(self.n._ceiling_hold_command_fault(self.refresh()))
            self.assertIsNone(self.n.ceiling_detach_pending_at)

        def test_stale_behavior_feedback_can_land_without_faking_a_behavior_status(self):
            n=self.n; self.clock += .6
            n.operator.header.stamp=n.operator_at=n.flight.header.stamp=n.flight_at=rospy.Time.now()
            reason=n._ceiling_hold_command_fault(rospy.Time.now())
            self.assertIn('状态反馈失效',reason)
            n._tick_ceiling_abort_land(rospy.Time.now(),reason)
            self.assertEqual(n.ceiling.state,S.STATE_SURFACE_HOLD)
            self.assertEqual(n.phase,'CEILING_LANDING')
            n._request_mode.assert_called_once_with('AUTO.LAND')
            self.assertFalse(n._ceiling_abort_land_live(rospy.Time.now(),attempt=2))

        def test_stale_or_released_operator_intent_is_a_fault(self):
            n=self.n;n.operator_at=rospy.Time.from_sec(8.)
            self.assertIn('指令反馈失效',n._ceiling_hold_command_fault(rospy.Time.now()))
            self.refresh();n.operator.enable_control=False
            self.assertIn('指令反馈失效',n._ceiling_hold_command_fault(rospy.Time.now()))

        def test_pilot_mode_change_and_kill_keep_their_priority(self):
            n=self.n;n.flight.mode='POSCTL'
            n._tick_ceiling_abort_land(rospy.Time.now(),'test command failure')
            n._request_mode.assert_not_called()
            n._reset.assert_called_once()


    class GuardReadbackStatusTests(unittest.TestCase):
        def setUp(self):
            self.fx=guard_fixtures.GroundFailsafeGuardTests(methodName='runTest')
            self.fx.setUp();self.addCleanup(self.fx.doCleanups)
            self.n=self.fx.n
            patch=mock.patch.object(rospy.Time,'now',return_value=rospy.Time.from_sec(10.))
            patch.start();self.addCleanup(patch.stop)
            self.n.ready=self.n.detail=self.n.status=mock.Mock()
            self.n.reason='pending'

        def test_ready_and_ui_report_require_actual_two_second_readback(self):
            self.fx.run_once()
            self.assertTrue(self.n.verified)
            self.assertEqual(self.n.readbacks['COM_OF_LOSS_T']['actual'],2.0)
            self.n.publish(None)
            payload=json.loads(self.n.status.publish.call_args.args[0].data)
            self.assertTrue(payload['verified'])
            self.assertEqual(payload['parameters']['COM_OF_LOSS_T']['expected'],2.0)
            self.assertEqual(payload['parameters']['COM_OBL_RC_ACT']['actual'],4)

        def test_failed_readback_is_visible_and_never_verified(self):
            self.n.transport._exchange.side_effect=lambda name: 4 if name=='COM_OBL_RC_ACT' else .2
            self.fx.run_once();self.n.publish(None)
            payload=json.loads(self.n.status.publish.call_args.args[0].data)
            self.assertFalse(payload['verified'])
            self.assertEqual(payload['parameters']['COM_OF_LOSS_T']['actual'],.2)
            self.assertIn('mismatch',payload['reason'])

        def test_two_second_link_window_accepts_one_hz_heartbeat(self):
            self.n.state=State(connected=True, armed=False)
            self.n.state.header.stamp=self.n.received=rospy.Time.from_sec(8.)
            self.assertTrue(type(self.n).connected(self.n))
            self.n.state.header.stamp=self.n.received=rospy.Time.from_sec(7.99)
            self.assertFalse(type(self.n).connected(self.n))

        def test_old_readbacks_cannot_remain_verified_after_disconnect(self):
            self.fx.run_once();self.n.connected.return_value=False;self.n.publish(None)
            payload=json.loads(self.n.status.publish.call_args.args[0].data)
            self.assertFalse(payload['verified'])
            self.assertFalse(payload['connected'])
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_motion_cases():
    """POSCTL ceiling lifecycle and feedback-fault boundaries; no flight commands."""
    import math
    import copy
    from threading import Lock
    import unittest
    from dataclasses import replace
    from unittest import mock

    import rospy
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget, EstimatorStatus, OpticalFlowRad, State
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import FluidPressure, Range
    from std_msgs.msg import String, UInt8
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S, OperatorCommand, AttachmentControlCandidate as C
    from px4_wall_ceiling_control.domain.ceiling_motion import CeilingMotionController, CeilingMotionSettings, limit_ceiling_attitude
    from px4_wall_ceiling_control.domain.geometry import rotate_vector, euler_from_quaternion
    from px4_wall_ceiling_control.domain.recovery_attitude_limits import attitude_from_axis_yaw
    from test_wall import _attachment_safety_cases
    _shared = _attachment_safety_cases()
    CeilingDecision = _shared.CeilingDecision
    OutputMux = _shared.OutputMux
    from test_wall import _flight_handover_cases
    Manager = _flight_handover_cases().Manager


    class CeilingEnvelopeTests(unittest.TestCase):
        def setUp(self):
            self.s = CeilingMotionSettings()

        def test_bad_limits_and_hysteresis_are_rejected(self):
            for change in ({'actual_tilt_resume_deg': 16.}, {'horizontal_drift_pause_m': .2},
                           {'attitude_max_tilt_deg': float('nan')}, {'motion_flow_future_tolerance_s': .2}):
                with self.assertRaises(ValueError):
                    replace(self.s, **change)

        def test_position_deadband_keeps_velocity_braking(self):
            c = CeilingMotionController(self.s)
            c.capture((0., 0.), 0., (0., 0., 1.), .53)
            q = c.attitude((.05, 0.), (.12, 0.), .05)
            self.assertEqual(c.horizontal.target, (0., 0.))
            self.assertLess(rotate_vector(q, (0., 0., 1.))[0], 0.)

        def test_large_drift_has_bounded_corrective_velocity_and_acceleration(self):
            c = CeilingMotionController(self.s)
            c.capture((0., 0.), .7, (0., 0., 1.), .53)
            for _ in range(100):
                q = c.attitude((2., -2.), (1., -1.), .05)
            self.assertLessEqual(math.hypot(*c.horizontal.target), .20+1e-9)
            self.assertLessEqual(math.hypot(*c.horizontal.acceleration), .40+1e-9)
            self.assertAlmostEqual(euler_from_quaternion(q)[2], .7)

        def test_final_envelope_limits_rc_trim_and_separate_axis_yaw_rates(self):
            desired = attitude_from_axis_yaw((.5, 0., math.sqrt(.75)), math.radians(60))
            previous = (0., 0., 0., 1.)
            q = limit_ceiling_attitude(desired, previous, .02, 0., self.s)
            self.assertLessEqual(math.degrees(math.acos(rotate_vector(q, (0., 0., 1.))[2])), .30+1e-6)
            self.assertAlmostEqual(math.degrees(euler_from_quaternion(q)[2]), .30, places=5)
            for _ in range(100):
                q = limit_ceiling_attitude(desired, q, .05, 0., self.s, contact=True)
            self.assertLessEqual(math.degrees(math.acos(rotate_vector(q, (0., 0., 1.))[2])), 5.+1e-6)
            self.assertLessEqual(abs(math.degrees(euler_from_quaternion(q)[2])), 10.+1e-6)

        def test_vertical_target_does_not_step_on_ascent_or_recovery(self):
            c = CeilingMotionController(self.s)
            self.assertAlmostEqual(c.vertical_target(.15, .02), .003)
            self.assertAlmostEqual(c.vertical_target(-.15, .02), 0.)

        def test_hold_yaw_follows_wheels_without_releasing_tilt_envelope(self):
            yaw = math.radians(90.)
            desired = attitude_from_axis_yaw((.5, 0., math.sqrt(.75)), yaw)
            previous = (0., 0., 0., 1.)
            q = limit_ceiling_attitude(desired, previous, .02, yaw, self.s,
                                      contact=True, follow_hold_yaw=True)
            self.assertAlmostEqual(euler_from_quaternion(q)[2], yaw)
            self.assertLessEqual(math.degrees(math.acos(rotate_vector(q, (0., 0., 1.))[2])), .30+1e-6)
            ordinary = limit_ceiling_attitude(desired, previous, .02, yaw, self.s, contact=True)
            self.assertAlmostEqual(math.degrees(euler_from_quaternion(ordinary)[2]), .30, places=5)

        def test_recovery_brakes_anywhere_in_ten_cm_band(self):
            c = CeilingMotionController(self.s)
            for error in (-.10, -.096, 0., .096, .10):
                self.assertEqual(c.recovery_velocity(error, .15), 0.)
            self.assertLess(c.recovery_velocity(.11, .15), 0.)
            self.assertGreater(c.recovery_velocity(-.11, .15), 0.)


    class CeilingMotionLifecycleTests(unittest.TestCase):
        def setUp(self):
            self.clock = 10.
            patch = mock.patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.clock))
            patch.start(); self.addCleanup(patch.stop)
            params = {'~motion_control_enabled': True,
                '~detach_baro_height_enabled': True,
                '~approach_settle_time_s': 0.,
                '~contact_distance_m': .056, '~target_compression_m': .006,
                '~surface_hold_thrust': .55, '~detach_drop_m': .50,
                '~recovery_height_tolerance_m': .05,
                '~detach_timeout_s': 20.}
            params.update(getattr(self, "extra_params", {}))
            with mock.patch.object(rospy, 'get_param', side_effect=lambda k, d=None: params.get(k, d)), \
                 mock.patch.object(rospy, 'Publisher'), mock.patch.object(rospy, 'Subscriber'), mock.patch.object(rospy, 'Timer'):
                self.n = CeilingDecision()
            self.n.status_publisher=mock.Mock()
            self.n.control_candidate_publisher=mock.Mock()
            self.reference_pressure = 101325.
            self.mode = 'POSCTL'
            self.n._on_operator(OperatorCommand(mode=OperatorCommand.MODE_CEILING, enable_control=True))

        def feed(self, dt=.10, distance=.5, x=0., y=0., vx=0., vz=0., drop=0., thrust=.53,
                 flow=True, state=True, tilt=0., rate=0., estimator=True,
                 pressure_drop=None, baro=True, vertical_position=True, flow_distance=None, frame="map", owner=1,
                 range_min=.03, yaw=0., yaw_rate=0.):
            self.clock += dt
            now = rospy.Time.now()
            odom = Odometry(); odom.header.stamp = now; odom.header.frame_id = frame
            odom.pose.pose.orientation = Quaternion(*attitude_from_axis_yaw((math.sin(tilt), 0., math.cos(tilt)), yaw))
            odom.pose.pose.position.x = x; odom.pose.pose.position.y = y
            odom.pose.pose.position.z = 2.-drop
            odom.twist.twist.linear.x = vx; odom.twist.twist.linear.z = vz
            odom.twist.twist.angular.y = rate
            odom.twist.twist.angular.z = yaw_rate
            self.n._on_odom(odom)
            if estimator:
                e = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                    velocity_vert_status_flag=True, pos_horiz_rel_status_flag=True, pos_vert_abs_status_flag=vertical_position)
                e.header.stamp = now; self.n._on_ceiling_estimator(e)
            if flow:
                if flow_distance is None:
                    flow_distance = 2.0
                f = OpticalFlowRad(quality=100, integration_time_us=100000, distance=flow_distance)
                f.header.stamp = now; self.n._on_ceiling_flow(f)
            if self.mode == 'POSCTL':
                target = AttitudeTarget(thrust=thrust, orientation=Quaternion(w=1.))
                target.header.stamp = now; self.n._on_ceiling_fcu_target(target)
            if state:
                st = State(connected=True, armed=True, mode=self.mode); st.header.stamp=now
                self.n._on_state(st)
            self.n._on_range(Range(range=distance, min_range=range_min, max_range=40.))
            self.n._on_operator(OperatorCommand(mode=OperatorCommand.MODE_CEILING, enable_control=True))
            pressure = self.reference_pressure*(1.+(drop if pressure_drop is None else pressure_drop)/44330.)**(1./.190294957)
            if baro:
                message = FluidPressure(fluid_pressure=pressure); message.header.stamp=now
                self.n._on_pressure(message)
            if self.mode == "OFFBOARD" and owner is not None:
                self.n._on_ceiling_owner(UInt8(data=owner))
            self.n._on_timer(None)
            return self.n.status_publisher.publish.call_args.args[0]

        def takeover(self):
            for _ in range(14):
                status = self.feed()
            self.assertTrue(status.motion_ready)
            self.assertTrue(status.baseline_ready)
            self.mode = 'OFFBOARD'
            self.feed()
            self.feed()
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def hold(self):
            self.takeover()
            for _ in range(20):
                self.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)

        def test_detach_captures_current_xy_once_locks_level_and_restores_xy_in_recovery(self):
            self.hold()
            # Model valid wheel travel with 1.5 deg ceiling contact pitch from 2.5 mm wheel stand height offset.
            for i in range(1, 11):
                self.feed(distance=.055, x=.05*i, y=-.03*i, tilt=math.radians(1.5))
            baseline = self.n.motion_controller.vertical_support
            yaw = self.n.motion_controller.yaw
            self.n.motion_controller.horizontal.integral = (.1, -.1)
            self.n._enter_state(S.STATE_DETACH, rospy.Time.now(), 'detach requested')
            self.assertEqual(self.n.motion_controller.xy, (.5, -.3))
            self.assertEqual(self.n.motion_drift, 0.)
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))
            self.assertEqual(self.n.motion_controller.vertical_support, baseline)
            self.assertEqual(self.n.motion_controller.yaw, yaw)
            for _ in range(5):
                status = self.feed(distance=.25, x=.55, y=-.30, vx=.12, tilt=0.)
            self.assertEqual(self.n.motion_controller.xy, (.5, -.3))
            self.assertEqual(self.n.motion_controller.horizontal.acceleration, (0., 0.))
            r, p, y = euler_from_quaternion(tuple(getattr(status.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r, 0., places=6)
            self.assertAlmostEqual(p, 0., places=6)
            self.assertAlmostEqual(y, yaw, places=6)
            self.n._enter_state(S.STATE_RECOVERY_HOVER, rospy.Time.now(), 'safe separation')
            self.assertEqual(self.n.motion_controller.xy, (.5, -.3))
            self.assertEqual(self.n.motion_controller.vertical_support, baseline)
            self.feed(distance=.60, x=.55, y=-.30, vx=.12, drop=.51)
            self.assertLess(self.n.motion_controller.horizontal.acceleration[0], 0.)

        def test_detach_rejects_stale_or_invalid_xy_without_rebasing(self):
            for invalid in ('stale', 'nan', 'unready', 'fatal'):
                with self.subTest(invalid=invalid):
                    self.setUp()
                    self.hold()
                    old = self.n.motion_controller.xy
                    if invalid == 'stale':
                        self.clock += 2.
                    elif invalid == 'nan':
                        self.n.odom.pose.pose.position.x = float('nan')
                    elif invalid == 'unready':
                        self.n.motion_ready = False
                    else:
                        self.n.motion_fatal = 'existing estimator fault'
                    self.n._enter_state(S.STATE_DETACH, rospy.Time.now(), 'detach requested')
                    self.assertEqual(self.n.motion_controller.xy, old)
                    self.assertTrue(self.n.motion_fatal)
                    if invalid == 'fatal':
                        self.assertEqual(self.n.motion_fatal, 'existing estimator fault')

        def test_capture_inherits_posctl_thrust_and_reference_and_no_echo_learning(self):
            self.takeover()
            self.assertAlmostEqual(self.n.motion_controller.vertical_support, .53)
            self.assertEqual(self.n.motion_controller.xy, (0., 0.))
            t = AttitudeTarget(thrust=.8, orientation=Quaternion(w=1.)); t.header.stamp=rospy.Time.now()
            self.n._on_ceiling_fcu_target(t)
            self.assertAlmostEqual(self.n.motion_controller.vertical_support, .53)
            candidate = self.n.control_candidate_publisher.publish.call_args.args[0]
            self.assertEqual(candidate.kind, C.KIND_ATTITUDE_THRUST)
            self.assertTrue(candidate.phase_valid)

        def test_entering_freezes_source_through_delayed_offboard_heartbeat(self):
            for _ in range(14):
                self.feed()
            self.feed(thrust=.70)
            self.n._on_ceiling_manager_phase(String(data='ENTERING'))
            self.assertTrue(self.n.motion_equilibrium.frozen)
            for _ in range(8):
                self.feed(thrust=.8)
            self.mode='OFFBOARD'
            self.feed()
            self.assertEqual(self.n.motion_fatal, '')
            self.assertAlmostEqual(self.n.motion_controller.vertical_support, .53)

        def test_expired_frozen_source_cannot_capture_offboard(self):
            for _ in range(14):
                self.feed()
            self.n._on_ceiling_manager_phase(String(data='ENTERING'))
            for _ in range(22):
                self.feed()
            self.mode='OFFBOARD'
            self.feed()
            self.assertIsNone(self.n.motion_controller.xy)
            self.assertTrue(self.n.motion_fatal)

        def test_wall_entering_does_not_freeze_ceiling_or_latch_fault(self):
            self.n._on_operator(OperatorCommand(mode=OperatorCommand.MODE_WALL, enable_control=True))
            self.n._on_ceiling_manager_phase(String(data='ENTERING'))
            self.assertFalse(self.n.motion_equilibrium.frozen)
            self.assertEqual(self.n.motion_fatal, '')

        def test_position_reset_fault_does_not_chase_original_reference(self):
            self.takeover()
            status=self.feed(x=2.)
            self.assertTrue(self.n.motion_fatal)
            self.assertEqual(self.n.motion_controller.horizontal.acceleration, (0., 0.))
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))

        def test_full_cycle_requires_real_recovery_and_confirmed_posctl(self):
            self.hold()
            self.n.detach_requested = True
            self.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_DETACH)
            status = self.feed(distance=.6, drop=.51, vz=-.4)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.assertFalse(status.recovery_ready)
            for _ in range(8):
                status = self.feed(distance=.6, drop=.51, vz=0.)
            self.assertTrue(status.recovery_ready)
            self.assertTrue(status.keep_ownership)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.mode = 'POSCTL'
            status = self.feed(distance=.6, drop=.51)
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.assertFalse(status.keep_ownership)

        def test_single_near_frame_enters_hold(self):
            self.takeover()
            status = self.feed(distance=.067)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.assertAlmostEqual(-status.thrust_body_z_normalized, .55)

        def test_near_frame_is_not_hidden_by_another_range_in_the_same_timer_period(self):
            self.takeover()
            self.n._on_range(Range(range=.067, min_range=.03, max_range=40.))
            status = self.feed(dt=.01, distance=.09)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.assertAlmostEqual(status.ceiling_distance_raw_m, .09)

        def test_recovery_handover_accepts_fifteen_cm_band_after_reaching_half_metre(self):
            self.hold();self.n.detach_requested=True;self.feed()
            self.feed(distance=.6,drop=.5)
            self.assertEqual(self.n.state,S.STATE_RECOVERY_HOVER)
            for drop in (.35,.65):
                for _ in range(8):
                    status=self.feed(distance=.6,drop=drop)
                self.assertTrue(status.recovery_ready)
            for drop in (.349,.651):
                status=self.feed(distance=.6,drop=drop)
                self.assertFalse(status.recovery_ready)

        def test_stability_below_half_metre_cannot_skip_initial_descent_threshold(self):
            self.hold();self.n.detach_requested=True;self.feed()
            for _ in range(8):
                status=self.feed(distance=.6,drop=.49)
            self.assertEqual(self.n.state,S.STATE_DETACH)
            self.assertFalse(status.recovery_ready)

        def test_no_timer_only_recovery_confirmation(self):
            self.hold(); self.n.detach_requested=True; self.feed()
            self.feed(drop=.51, distance=.6)
            self.n._ceiling_recovery_ready(rospy.Time.now())
            self.clock += .3
            self.assertFalse(self.n._ceiling_recovery_ready(rospy.Time.now()))

        def test_contact_disables_position_pi_and_keeps_hold_thrust(self):
            self.hold()
            self.n.motion_controller.horizontal.integral = (.1, .1)
            status = self.feed(distance=.055, x=.25, vx=.1)
            self.assertAlmostEqual(-status.thrust_body_z_normalized, .55)
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))

        def test_excessive_drift_pauses_ascent_then_requires_hysteresis(self):
            self.takeover()
            self.feed(x=.60)  # Keep individual steps below the odometry jump guard.
            for _ in range(5):
                status = self.feed(x=.90)
            self.assertFalse(status.motion_paused)
            for _ in range(5):
                status = self.feed(x=1.10)
            self.assertTrue(status.motion_paused)
            for _ in range(6):
                status = self.feed(x=.61)
            self.assertTrue(status.motion_paused)
            for _ in range(4):
                status = self.feed(x=.60)
            self.assertTrue(status.motion_paused)  # Recovery must persist for 0.5 s.
            for _ in range(4):
                status = self.feed(x=.60)
            self.assertFalse(status.motion_paused)
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def test_contact_failure_establishes_abort_descent_pressure_reference(self):
            self.takeover()
            self.n._enter_state(S.STATE_ATTACH_CONTROL, rospy.Time.now(), 'contact')
            self.assertIsNone(self.n.hold_pressure_pa)
            self.n.detach_requested=True
            self.feed(distance=.08)
            self.assertEqual(self.n.state, S.STATE_DETACH)
            self.assertIsNotNone(self.n.hold_pressure_pa)
            self.assertIsNotNone(self.n._height_feedback(rospy.Time.now()))

        def test_flow_loss_pauses_then_latches_fault_without_resuming_old_action(self):
            self.takeover()
            for _ in range(32):
                status = self.feed(flow=False)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertTrue(status.keep_ownership)
            for _ in range(10):
                self.feed()
            self.assertEqual(self.n.state, S.STATE_ABORT)

        def test_position_reset_latches_fault_instead_of_chasing_old_reference(self):
            self.takeover()
            self.feed(x=2.)
            self.assertEqual(self.n.state, S.STATE_ABORT)

        def test_duplicate_flow_cannot_renew_feedback(self):
            self.takeover()
            f = self.n.motion_flow
            self.n._on_ceiling_flow(f)
            self.n._prepare_ceiling_motion(rospy.Time.now())
            self.assertFalse(self.n.motion_ready)

        def test_detach_remains_moving_toward_exact_threshold(self):
            self.hold(); self.n.detach_requested=True; self.feed()
            for _ in range(15):
                status = self.feed(distance=.6, drop=.499)
            self.assertEqual(self.n.state, S.STATE_DETACH)
            self.assertLess(status.target_vertical_speed_mps, -.04)

        def test_contact_angular_rate_guard_requests_controlled_detach(self):
            self.hold()
            for _ in range(4):
                self.feed(distance=.055, rate=math.radians(35.))
            self.assertEqual(self.n.state, S.STATE_DETACH)

        def test_hold_wheel_turn_follows_heading_without_contact_fault(self):
            self.hold()
            for i in range(1, 21):
                yaw = math.radians(4.5*i)
                status = self.feed(distance=.055, yaw=yaw, yaw_rate=math.radians(45.))
                self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
                self.assertFalse(self.n.motion_contact_unsafe)
                self.assertAlmostEqual(euler_from_quaternion(tuple(
                    getattr(status.attitude_setpoint, k) for k in 'xyzw'))[2], yaw)
            self.assertAlmostEqual(-status.thrust_body_z_normalized, .55)

        def test_hold_wheel_turn_rotates_body_fixed_equilibrium_trim_with_heading(self):
            c = CeilingMotionController(self.s if hasattr(self, 's') else CeilingMotionSettings())
            roll0 = math.radians(4.5)
            q0 = attitude_from_axis_yaw((0., -math.sin(roll0), math.cos(roll0)), 0.)
            c.capture((0., 0.), 0., rotate_vector(q0, (0., 0., 1.)), .53)
            q90 = c.follow_heading(math.radians(90.))
            r, p, y = euler_from_quaternion(q90)
            self.assertAlmostEqual(r, roll0, places=5)
            self.assertAlmostEqual(p, 0., places=5)
            self.assertAlmostEqual(y, math.radians(90.), places=5)

        def test_early_detach_reverses_configured_ceiling_pitch_and_tracks_raw_release_clearance(self):
            self.hold()
            self.feed(distance=.055, tilt=math.radians(1.5))
            self.n.detach_requested = True
            status = self.feed(distance=.048, vx=.35, tilt=math.radians(1.5))
            self.assertEqual(self.n.state, S.STATE_DETACH)
            self.assertFalse(self.n.motion_contact_released)
            r, p, _ = euler_from_quaternion(tuple(getattr(status.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r, 0., places=6)
            self.assertAlmostEqual(p, 0., places=6)
            # Raw top range crosses 6 cm without waiting for LPF lag.
            for _ in range(3):
                status = self.feed(distance=.062, vx=.35, tilt=0.)
            self.assertTrue(self.n.motion_contact_released)
            r, p, _ = euler_from_quaternion(tuple(getattr(status.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r, 0., places=6)
            self.assertAlmostEqual(p, 0., places=6)

        def test_detach_reverses_parameterized_ceiling_pitch_without_quintic_and_locks_descent(self):
            self.hold()
            # Default detach_flip_pitch_deg is 1.5 deg. Simulate 1.5 deg body pitch at yaw=32 deg on ceiling.
            yaw = math.radians(32.)
            for step_yaw in (8., 16., 24., 32.):
                y_rad = math.radians(step_yaw)
                # Body pitch = +1.5 deg, body roll = 0 deg -> world axis = (cos(y)*sin(1.5°), sin(y)*sin(1.5°), cos(1.5°)).
                status = self.feed(distance=.055, yaw=y_rad)
                q_body_pitch = attitude_from_axis_yaw(
                    (math.cos(y_rad)*math.sin(math.radians(1.5)),
                     math.sin(y_rad)*math.sin(math.radians(1.5)),
                     math.cos(math.radians(1.5))), y_rad)
                self.n.odom.pose.pose.orientation = Quaternion(*q_body_pitch)
            self.assertEqual(self.n.state, S.STATE_SURFACE_HOLD)
            self.n.detach_requested = True
            # Enter DETACH with body pitch still at +1.5 deg: target immediately steps to 0 deg (no quintic), descent held.
            self.clock += .05
            now = rospy.Time.now()
            self.n.odom.header.stamp = now
            self.n._on_odom(self.n.odom)
            entry = self.feed(dt=.02, distance=.055, yaw=yaw, vx=.20)
            # Re-feed with +1.5 deg body pitch before flip completes.
            self.n._enter_state(S.STATE_SURFACE_HOLD, rospy.Time.now(), 'reset hold')
            self.n.odom.pose.pose.orientation = Quaternion(*q_body_pitch)
            self.n._on_odom(self.n.odom)
            self.n._enter_state(S.STATE_DETACH, rospy.Time.now(), 'detach requested')
            entry = self.n._build_status(rospy.Time.now(), .02)
            self.assertFalse(self.n.detach_level_ready)
            self.assertEqual(entry.target_vertical_speed_mps, 0.)
            r_cmd, p_cmd, y_cmd = euler_from_quaternion(tuple(getattr(entry.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r_cmd, 0., places=6)
            self.assertAlmostEqual(p_cmd, 0., places=6)
            self.assertAlmostEqual(y_cmd, yaw, places=6)
            # Also verify relative flip on sloped ceiling (+2.1 deg attached - 1.5 deg flip = +0.6 deg locked target).
            q_sloped = attitude_from_axis_yaw(
                (math.cos(yaw)*math.sin(math.radians(2.1)),
                 math.sin(yaw)*math.sin(math.radians(2.1)),
                 math.cos(math.radians(2.1))), yaw)
            self.n.odom.pose.pose.orientation = Quaternion(*q_sloped)
            self.n._on_odom(self.n.odom)
            self.n._init_detach_leveling(rospy.Time.now())
            self.assertAlmostEqual(math.degrees(self.n.detach_target_pitch_rad), .6, places=4)
            # Reset to horizontal ceiling (+1.5 deg -> 0.0 deg): while measured pitch is 1.1 deg (> 0.5 deg tol), hold descent.
            self.n.odom.pose.pose.orientation = Quaternion(*q_body_pitch)
            self.n._on_odom(self.n.odom)
            self.n._init_detach_leveling(rospy.Time.now())
            waiting = self.feed(dt=.15, distance=.055, tilt=math.radians(1.3), yaw=yaw, vx=.20)
            self.assertFalse(self.n.detach_level_ready)
            self.assertEqual(waiting.target_vertical_speed_mps, 0.)
            # Once measured pitch enters +-0.5 deg around 0 deg, detach_level_ready latches and locked-attitude descent begins.
            descending = self.feed(dt=.05, distance=.08, drop=.02, tilt=math.radians(.3), yaw=yaw, x=.20, vx=.25)
            self.assertTrue(self.n.detach_level_ready)
            self.assertFalse(self.n.detach_level_timed_out)
            self.assertLess(descending.target_vertical_speed_mps, 0.)
            r_lock, p_lock, y_lock = euler_from_quaternion(tuple(getattr(descending.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r_lock, 0., places=6)
            self.assertAlmostEqual(p_lock, 0., places=6)
            self.assertAlmostEqual(y_lock, yaw, places=6)

        def test_detach_pitch_flip_short_timeout_fallback_unlocks_descent(self):
            self.hold()
            self.n.detach_requested = True
            self.feed(dt=.05, distance=.055, tilt=math.radians(1.5))
            for _ in range(7):
                status = self.feed(dt=.10, distance=.055, tilt=math.radians(1.4))
                self.assertFalse(self.n.detach_level_ready)
                self.assertEqual(status.target_vertical_speed_mps, 0.)
            fallback = self.feed(dt=.10, distance=.055, tilt=math.radians(1.4))
            self.assertTrue(self.n.detach_level_ready)
            self.assertTrue(self.n.detach_level_timed_out)
            self.assertLess(fallback.target_vertical_speed_mps, 0.)
            r, p, _ = euler_from_quaternion(tuple(getattr(fallback.attitude_setpoint, k) for k in 'xyzw'))
            self.assertAlmostEqual(r, 0., places=6)
            self.assertAlmostEqual(p, 0., places=6)

        def test_hold_wheel_turn_keeps_contact_loss_protection(self):
            self.hold()
            status = self.feed(distance=.3, yaw=.05, yaw_rate=math.radians(45.))
            self.assertNotEqual(self.n.state, S.STATE_SURFACE_HOLD)

        def test_replayed_pressure_cannot_qualify_recovery_height(self):
            self.hold(); self.n.detach_requested=True; self.feed()
            pressure = FluidPressure(fluid_pressure=self.reference_pressure)
            pressure.header.stamp=rospy.Time.from_sec(self.clock-2.)
            self.n._on_pressure(pressure)
            self.assertIsNone(self.n._height_feedback(rospy.Time.now()))

        def test_fast_descent_does_not_pass_recovery_or_timer_only_wait(self):
            self.hold(); self.n.detach_requested=True; self.feed()
            for _ in range(12):
                status = self.feed(drop=.51, distance=.6, vz=-.35)
            self.assertFalse(status.recovery_ready)
            self.assertGreater(-status.thrust_body_z_normalized, self.n.motion_controller.vertical_support)

        def test_recovery_entry_reanchors_xy_and_clears_detach_drift_pause_deadlock(self):
            self.hold(); self.n.detach_requested=True; self.feed(distance=.055)
            self.assertEqual(self.n.state, S.STATE_DETACH)
            # Drift smoothly past horizontal_drift_pause_m (1.0m default) during DETACH.
            for x in (.4, .8, 1.2, 1.5, 1.5, 1.5):
                status = self.feed(distance=.25, x=x, drop=.20)
            self.assertTrue(status.motion_paused)
            self.assertIsNotNone(self.n.motion_pause_at)
            # Complete separation: entering RECOVERY_HOVER must re-anchor XY and clear pause.
            status = self.feed(distance=.60, x=1.5, drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.assertEqual(self.n.motion_controller.xy, (1.5, 0.))
            self.assertFalse(status.motion_paused)
            self.assertIsNone(self.n.motion_pause_at)
            for _ in range(8):
                status = self.feed(distance=.60, x=1.5, drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.assertTrue(status.recovery_ready)

        def test_recovery_hover_times_out_at_four_seconds_if_unstable(self):
            self.hold(); self.n.detach_requested=True; self.feed(distance=.055)
            self.feed(distance=.60, drop=.51, vz=-.35)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            for _ in range(38):
                status = self.feed(dt=.10, distance=.60, drop=.51, vx=.30)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            for _ in range(4):
                status = self.feed(dt=.10, distance=.60, drop=.51, vx=.30)
            self.assertEqual(self.n.state, S.STATE_ABORT)
            self.assertIn('recovery did not stabilize before timeout', status.reason)


    class CeilingFinalOutputTests(unittest.TestCase):
        def setUp(self):
            self.now=rospy.Time.from_sec(10.)
            clock=mock.patch.object(rospy.Time, 'now', return_value=self.now)
            clock.start(); self.addCleanup(clock.stop)
            n=self.n=OutputMux.__new__(OutputMux)
            n.ceiling_motion_enabled=True; n.ceiling_motion_settings=CeilingMotionSettings()
            n.ceiling_candidate_timeout_s=.2; n.ceiling_retired_maneuvers=set()
            n.ceiling_maneuver_id=None; n.ceiling_last_sequence=0; n.ceiling_last_source=None
            n.ceiling_candidate_snapshot=None
            n.ceiling_candidate_lock = Lock()
            n.output_enabled = True
            n.owner = OutputMux.OWNER_CEILING
            n._flight_ready = mock.Mock(return_value=True)
            n._odom_fresh = mock.Mock(return_value=True)
            n._assisted_attitude=lambda now,q,*args:q
            n._attitude_target=lambda now,q,t:AttitudeTarget(orientation=q,thrust=t)
            n._limit_final_recovery_target=lambda now,t,*args:t
            n._limit_final_approach_target=lambda now,t,*args:t
            n.attitude_publisher=mock.Mock(); n._remember_publication=mock.Mock()
            n.last_published_control=((0.,0.,0.,1.),.53,rospy.Time.from_sec(9.98),C.SOURCE_CEILING)
            self.c=C(source=C.SOURCE_CEILING,kind=C.KIND_ATTITUDE_THRUST,phase_valid=True,
                control_phase=S.STATE_APPROACH,maneuver_id='ceiling-a',control_sequence=1,
                keep_ownership=True,valid=True,thrust_normalized=.53,ceiling_yaw_reference_rad=0.)
            self.c.header.stamp=self.now
            self.c.attitude_setpoint=Quaternion(*attitude_from_axis_yaw((.4,0.,math.sqrt(.84)),math.radians(40)))

        def test_final_publisher_applies_slew_after_all_trim_and_keeps_thrust(self):
            self.n._on_ceiling_candidate(self.c)
            result=self.n._publish_candidate(self.now,self.c)
            self.assertEqual(result,OutputMux.OUTPUT_ATTITUDE_THRUST)
            target=self.n.attitude_publisher.publish.call_args.args[0]
            q=tuple(getattr(target.orientation,k) for k in 'xyzw')
            self.assertLessEqual(math.degrees(math.acos(rotate_vector(q,(0.,0.,1.))[2])),.30+1e-6)
            self.assertAlmostEqual(target.thrust,.53)

        def test_expired_candidate_is_rejected_again_at_publication(self):
            self.n._on_ceiling_candidate(self.c)
            self.n.ceiling_candidate_snapshot=(self.c,rospy.Time.from_sec(9.))
            self.assertEqual(self.n._publish_candidate(self.now,self.c),OutputMux.OUTPUT_NONE)
            self.n.attitude_publisher.publish.assert_not_called()

        def test_same_hold_update_does_not_skip_publication(self):
            self.c.control_phase = S.STATE_SURFACE_HOLD
            self.n._on_ceiling_candidate(self.c)
            newer = copy.deepcopy(self.c)
            newer.header.stamp = self.now + rospy.Duration(.001)
            newer.control_sequence += 1
            newer.thrust_normalized = .60

            def receive_during_calculation(now, target, *args):
                with mock.patch.object(rospy.Time, "now", return_value=newer.header.stamp):
                    self.n._on_ceiling_candidate(newer)
                return target

            self.n._limit_final_approach_target = receive_during_calculation
            with mock.patch.object(rospy.Time, "now", return_value=newer.header.stamp):
                self.assertEqual(self.n._publish_candidate(self.now, self.c), OutputMux.OUTPUT_ATTITUDE_THRUST)
            self.assertIs(self.n.ceiling_candidate_snapshot[0], newer)
            target = self.n.attitude_publisher.publish.call_args.args[0]
            self.assertAlmostEqual(target.thrust, self.c.thrust_normalized)

        def test_detach_update_blocks_hold_publication(self):
            self.c.control_phase = S.STATE_SURFACE_HOLD
            self.n._on_ceiling_candidate(self.c)
            detach = copy.deepcopy(self.c)
            detach.header.stamp = self.now + rospy.Duration(.001)
            detach.control_sequence += 1
            detach.control_phase = S.STATE_DETACH

            def receive_during_calculation(now, target, *args):
                self.n._on_ceiling_candidate(detach)
                return target

            self.n._limit_final_approach_target = receive_during_calculation
            with mock.patch.object(rospy.Time, "now", return_value=detach.header.stamp):
                self.assertEqual(self.n._publish_candidate(self.now, self.c), OutputMux.OUTPUT_NONE)
            self.n.attitude_publisher.publish.assert_not_called()
            self.assertEqual(self.n.ceiling_publish_rejection, "ceiling_candidate_context_changed")

        def test_kill_update_blocks_publication(self):
            self.n._on_ceiling_candidate(self.c)
            self.n.kill_guard_enabled = True
            self.n.kill_status_at = self.now
            self.n.kill_status = {"valid": True, "active": False}

            def activate_kill_during_calculation(now, target, *args):
                self.n.kill_status = {"valid": True, "active": True}
                return target

            self.n._limit_final_approach_target = activate_kill_during_calculation
            self.assertEqual(self.n._publish_candidate(self.now, self.c), OutputMux.OUTPUT_NONE)
            self.n.attitude_publisher.publish.assert_not_called()
            self.assertEqual(self.n.ceiling_publish_rejection, "kill_active_or_stale")

        def test_replay_and_old_release_cannot_replace_current_attempt(self):
            self.n._on_ceiling_candidate(self.c)
            old=copy.deepcopy(self.c); old.maneuver_id='previous';old.keep_ownership=False
            old.control_phase=S.STATE_NORMAL_FLIGHT
            self.n._on_ceiling_candidate(old)
            self.assertIs(self.n.ceiling_candidate,self.c)
            replay=copy.deepcopy(self.c);replay.thrust_normalized=.8
            self.n._on_ceiling_candidate(replay)
            self.assertIs(self.n.ceiling_candidate,self.c)

        def test_entering_prestream_retains_original_posctl_source(self):
            n=self.n
            n._operator_mode=lambda now:OperatorCommand.MODE_CEILING
            n._handover_source_ready=lambda now:True
            n._cancel_vertical_active=lambda now:False
            n.match_fcu_thrust_on_handover=True
            n.flight_state=State(mode='POSCTL')
            n.fcu_attitude_target=AttitudeTarget(orientation=Quaternion(w=1.),thrust=.53)
            n._attitude_target=lambda now,q,t,**kw:AttitudeTarget(orientation=q,thrust=t)
            n._on_manager_phase(String(data='ENTERING'))
            n._on_fcu_attitude_target(AttitudeTarget(orientation=Quaternion(w=1.),thrust=.8))
            target=n._prestream_attitude_target(self.now+rospy.Duration(.8))
            self.assertAlmostEqual(target.thrust,.53)
            self.assertAlmostEqual(n.fcu_attitude_target.thrust,.53)


    class CeilingPositionGateTests(unittest.TestCase):
        def test_queued_request_cannot_take_over_without_live_motion_and_baseline(self):
            m = Manager.__new__(Manager)
            m.ceiling_distance_gate_enabled = m.ceiling_motion_enabled = True
            m.selected_mode = OperatorCommand.MODE_CEILING
            m.status_timeout_s = .5
            now = rospy.Time.from_sec(10.)
            m.ceiling_at = now
            m.ceiling = S(activation_ready=True, motion_control_enabled=True,
                motion_ready=True, baseline_ready=False)
            m.ceiling.header.stamp = now
            self.assertFalse(m._ceiling_takeover_ready(now))
            self.assertIn('平衡姿态和推力基准', m._ceiling_wait_reason(now))
            m.ceiling.motion_ready = False
            m.ceiling.motion_reason = '光流过期'
            self.assertFalse(m._ceiling_takeover_ready(now))
            self.assertIn('光流过期', m._ceiling_wait_reason(now))

        def test_altctl_is_not_a_ceiling_entry_or_return_mode(self):
            m = Manager.__new__(Manager)
            m.selected_mode = OperatorCommand.MODE_CEILING
            self.assertEqual(m._pilot_mode(), 'POSCTL')

        def test_recovery_and_position_estimate_both_required_for_handover(self):
            m = Manager.__new__(Manager)
            m.ceiling_baro_handover_enabled = True; m.selected_mode=OperatorCommand.MODE_CEILING
            m.status_timeout_s=.5; m.estimator_timeout_s=1.5
            now = rospy.Time.from_sec(10.); m.ceiling_at=m.estimator_at=now
            m.estimator = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                velocity_vert_status_flag=True, pos_horiz_rel_status_flag=True)
            m.ceiling = S(state=S.STATE_DETACH, detach_height_ready=True, baro_fresh=True, baro_reference_ready=True)
            self.assertFalse(m._ceiling_baro_handover_ready(now))
            m.ceiling.state=S.STATE_RECOVERY_HOVER; m.ceiling.recovery_ready=True
            m.ceiling.header.stamp=now;m.ceiling.recovery_attitude_locked=True;m.ceiling.recovery_lock_time=now-rospy.Duration(.2)
            m.operator=OperatorCommand(mode=OperatorCommand.MODE_CEILING,enable_control=True,source='terminal')
            m.operator.header.stamp=now;m.operator.pilot_handover_request_time=now-rospy.Duration(.1)
            m.operator_at=now;m.operator_timeout_s=.5
            self.assertTrue(m._ceiling_baro_handover_ready(now))
            m.estimator.pos_horiz_rel_status_flag=False
            self.assertFalse(m._ceiling_baro_handover_ready(now))
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_owner_confirmation_cases():
    """Output arbitration must acknowledge this attempt before ascent starts."""
    import unittest
    import rospy
    from std_msgs.msg import UInt8
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as S
    fixtures = _ceiling_console_flow_cases()


    class CeilingOwnerConfirmationTests(unittest.TestCase):
        def setUp(self):
            self.f = fixtures.CeilingConsoleFlowTests(methodName='runTest')
            self.f.setUp()
            self.addCleanup(self.f.doCleanups)
            self.n = self.f.n
            self.f.sample(10., .5)
            self.n.motion_owner = 1
            self.n.motion_owner_at = rospy.Time.now()
            self.n._update_state_machine(rospy.Time.now())
            self.assertEqual(self.n.state, S.STATE_CEILING_ARMED)

        def tick(self, t, owner=None, distance=.5):
            self.f.sample(t, distance)
            self.f.odom(2.)
            if owner is not None:
                self.n._on_ceiling_owner(UInt8(data=owner))
            self.n._update_state_machine(rospy.Time.now())
            return self.n._build_control_candidate(self.n._build_status(rospy.Time.now(), .02))

        def test_wait_continues_request_and_never_climbs_without_owner(self):
            for t, owner in ((10.1, None), (10.2, 0), (10.3, 2), (15.9, None)):
                c = self.tick(t, owner)
                self.assertEqual(self.n.state, S.STATE_CEILING_ARMED)
                self.assertTrue(c.acquire_request)
                self.assertTrue(c.keep_ownership)
                self.assertTrue(c.valid)
                self.assertEqual(c.velocity_z_enu_mps, 0.)

        def test_only_fresh_receipt_after_this_attempt_allows_approach(self):
            for receipt in (9.9, 10., 10.1, 10.6):
                self.n.motion_owner = 1
                self.n.motion_owner_at = rospy.Time.from_sec(receipt)
                self.tick(10.5)
                self.assertEqual(self.n.state, S.STATE_CEILING_ARMED)
            self.tick(10.6, 1)
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def test_timeout_withdraws_request_and_latches_until_release(self):
            c = self.tick(16., 1)
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.assertTrue(self.n.rearm_required)
            self.assertFalse(c.acquire_request)
            self.assertFalse(c.keep_ownership)
            self.assertFalse(c.valid)
            self.tick(16.1, 1)
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.n._mode_requested = self.n._arm_requested = lambda *a: False
            self.tick(16.2)
            self.assertFalse(self.n.rearm_required)
            self.n._mode_requested = self.n._arm_requested = lambda *a: True
            self.tick(16.3)
            self.assertEqual(self.n.state, S.STATE_CEILING_ARMED)
            self.tick(16.4)
            self.assertEqual(self.n.state, S.STATE_CEILING_ARMED)
            self.tick(16.5, 1)
            self.assertEqual(self.n.state, S.STATE_APPROACH)

        def test_invalid_range_cannot_extend_owner_deadline(self):
            self.tick(15., distance=255.)
            c = self.tick(16., distance=255.)
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.assertFalse(c.acquire_request)
            self.assertFalse(c.keep_ownership)

        def test_release_cancels_before_acknowledgment(self):
            self.n._mode_requested = self.n._arm_requested = lambda *a: False
            c = self.tick(10.1)
            self.assertEqual(self.n.state, S.STATE_NORMAL_FLIGHT)
            self.assertFalse(c.acquire_request)
            self.assertFalse(c.keep_ownership)


    class CeilingMotionOwnerConfirmationTests(unittest.TestCase):
        def setUp(self):
            lifecycle = _ceiling_motion_cases()
            self.f = lifecycle.CeilingMotionLifecycleTests(methodName='runTest')
            self.f.setUp()
            self.addCleanup(self.f.doCleanups)
            for _ in range(14):
                self.f.feed()
            self.f.mode = 'OFFBOARD'
            self.f.feed(owner=None)
            self.assertEqual(self.f.n.state, S.STATE_CEILING_ARMED)

        def test_motion_candidate_keeps_requesting_without_climbing_until_ack(self):
            for _ in range(20):
                status = self.f.feed(owner=0)
                candidate = self.f.n.control_candidate_publisher.publish.call_args.args[0]
                self.assertEqual(status.state, S.STATE_CEILING_ARMED)
                self.assertTrue(candidate.acquire_request)
                self.assertTrue(candidate.valid)
                self.assertEqual(self.f.n.motion_last_target_vz, 0.)
            self.f.feed(owner=1)
            self.assertEqual(self.f.n.state, S.STATE_APPROACH)

        def test_missing_owner_cancels_motion_without_automatic_landing(self):
            for _ in range(65):
                status = self.f.feed(owner=None)
            self.assertEqual(status.state, S.STATE_NORMAL_FLIGHT)
            self.assertFalse(status.abort_land_requested)
            self.assertFalse(status.acquire_request)
            self.assertFalse(status.keep_ownership)
            self.assertTrue(self.f.n.rearm_required)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_rc_assist_cases():
    """Ceiling roll/pitch assistance and wall compatibility at the output boundary."""
    import math
    import unittest
    from unittest import mock

    import rospy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import Odometry
    from px4_wall_ceiling_control.msg import AttachmentControlCandidate as Candidate
    from px4_wall_ceiling_control.msg import CeilingAttachmentStatus as Ceiling
    from px4_wall_ceiling_control.msg import OperatorCommand
    from test_wall import _flight_handover_cases
    handover = _flight_handover_cases()


    class CeilingRcAssistTest(unittest.TestCase):
        def fixture(self):
            node, now = handover.FlightHandoverTest()._roll_yaw_fixture()
            node.rc_ceiling_roll_pitch_enabled = True
            node.rc_calibration['pitch'] = (1, 1000, 1500, 2000, False)
            node.ceiling_status = Ceiling(state=Ceiling.STATE_APPROACH)
            node.ceiling_status_at = now
            node.operator = OperatorCommand(enable_control=True, mode=OperatorCommand.MODE_CEILING)
            node.operator_at = now
            node.rc_channels = (2000, 1000, 9999, 9999)
            return node, now

        def tick(self, node, seconds):
            now = rospy.Time.from_sec(seconds)
            node.rc_at = node.flight_state_at = node.ceiling_status_at = node.wall_status_at = now
            node.operator_at = now
            return now

        def test_ceiling_phases_bound_both_axes_and_ignore_yaw(self):
            for state, bound in ((Ceiling.STATE_APPROACH, 5), (Ceiling.STATE_DETACH, 0),
                                 (Ceiling.STATE_RECOVERY_HOVER, 5),
                                 (Ceiling.STATE_ATTACH_CONTROL, 2), (Ceiling.STATE_SURFACE_HOLD, 2),
                                 (Ceiling.STATE_NORMAL_FLIGHT, 0), (Ceiling.STATE_CEILING_ARMED, 0),
                                 (Ceiling.STATE_ABORT, 0)):
                with self.subTest(state=state):
                    node, _ = self.fixture()
                    node.ceiling_status.state = state
                    for i in range(1, 11):
                        now = self.tick(node, 10 + i * .1)
                        node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
                    self.assertAlmostEqual(math.degrees(node.rc_roll_rad), bound)
                    self.assertAlmostEqual(math.degrees(node.rc_pitch_rad), -bound)
                    self.assertEqual(node.rc_yaw_rad, 0)
                    preview = node.rc_preview_publisher.publish.call_args.args[0]
                    self.assertAlmostEqual(preview.vector.y, -bound)
                    self.assertEqual(preview.vector.z, 0)

        def test_phase_tightening_and_stale_status_clamp_immediately(self):
            node, now = self.fixture()
            node.rc_roll_rad = math.radians(5)
            node.rc_pitch_rad = math.radians(-5)
            node.ceiling_status.state = Ceiling.STATE_SURFACE_HOLD
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertAlmostEqual(math.degrees(node.rc_roll_rad), 2)
            self.assertAlmostEqual(math.degrees(node.rc_pitch_rad), -2)
            node.ceiling_status_at = rospy.Time.from_sec(9)
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertEqual(node.rc_roll_rad, 0)
            self.assertEqual(node.rc_pitch_rad, 0)

        def test_slew_stale_rc_and_offboard_exit_reset(self):
            node, _ = self.fixture()
            now = self.tick(node, 10.1)
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertAlmostEqual(math.degrees(node.rc_roll_rad), 1)
            self.assertAlmostEqual(math.degrees(node.rc_pitch_rad), -1)
            now = self.tick(node, 10.2)
            node.rc_at = rospy.Time.from_sec(9)
            with mock.patch.object(rospy, 'logwarn_throttle'):
                node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertAlmostEqual(node.rc_roll_rad, 0)
            self.assertAlmostEqual(node.rc_pitch_rad, 0)
            for mode in ('ALTCTL', 'POSCTL'):
                node.rc_roll_rad = node.rc_pitch_rad = node.rc_yaw_rad = .1
                node.flight_state.mode = mode
                base = Quaternion(z=.5, w=math.sqrt(.75))
                self.assertEqual(node._assisted_attitude(now, base, Candidate.SOURCE_CEILING), base)
                self.assertEqual((node.rc_roll_rad, node.rc_pitch_rad, node.rc_yaw_rad), (0, 0, 0))

        def test_state_callback_clears_trim_even_without_altctl_prestream(self):
            node, now = self.fixture()
            for mode in ('ALTCTL', 'OFFBOARD'):
                node.rc_roll_rad = node.rc_pitch_rad = node.rc_yaw_rad = .1
                with mock.patch.object(rospy.Time, 'now', return_value=now):
                    node._on_state(handover.State(mode=mode))
                self.assertEqual((node.rc_roll_rad, node.rc_pitch_rad, node.rc_yaw_rad), (0, 0, 0))

        def test_ready_uses_selected_axes_including_prestream(self):
            node, now = self.fixture()
            self.assertTrue(node._rc_ready(now))  # Ceiling selected, invalid yaw ignored.
            self.assertTrue(node._rc_ready(now, Candidate.SOURCE_CEILING))
            self.assertFalse(node._rc_ready(now, Candidate.SOURCE_WALL))
            node.rc_channels = (2000, 9999, 9999, 2000)
            self.assertFalse(node._rc_ready(now))
            self.assertTrue(node._rc_ready(now, Candidate.SOURCE_WALL))
            node.operator.mode = OperatorCommand.MODE_WALL
            self.assertTrue(node._rc_ready(now))

        def wall_control(self, node, now):
            # Match the atomic phase metadata required by an owned wall command.
            candidate = Candidate(source=Candidate.SOURCE_WALL, phase_valid=True,
                                  control_phase=node.wall_status.state,
                                  maneuver_id="ceiling-axis-switch-test",
                                  control_sequence=max(1, int(now.to_nsec())))
            candidate.header.stamp = now
            return candidate

        def test_axis_switch_does_not_transfer_old_trim(self):
            node, _ = self.fixture()
            node.rc_channels = (2000, 2000, 1500, 2000)
            for i in range(1, 11):
                now = self.tick(node, 10 + i * .1)
                node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_WALL,
                                        self.wall_control(node, now))
            self.assertNotEqual(node.rc_yaw_rad, 0)
            now = self.tick(node, 11.1)
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertEqual((node.rc_roll_rad, node.rc_pitch_rad, node.rc_yaw_rad), (0, 0, 0))
            now = self.tick(node, 11.2)
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_CEILING)
            self.assertGreater(node.rc_pitch_rad, 0)
            now = self.tick(node, 11.3)
            node._assisted_attitude(now, Quaternion(w=1), Candidate.SOURCE_WALL,
                                        self.wall_control(node, now))
            self.assertEqual((node.rc_roll_rad, node.rc_pitch_rad, node.rc_yaw_rad), (0, 0, 0))

        def test_px4_pitch_mapping_calibration_and_direction(self):
            node, _ = self.fixture()
            values = {'RC_MAP_ROLL': 2, 'RC_MAP_PITCH': 5, 'RC_MAP_YAW': 7}
            for channel in (2, 5, 7):
                for suffix, value in (('MIN', 1100), ('TRIM', 1510), ('MAX', 1900), ('REV', 1)):
                    values['RC%d_%s' % (channel, suffix)] = value
            def get(param_id):
                return mock.Mock(success=True, value=mock.Mock(integer=values[param_id], real=values[param_id]))
            with mock.patch.object(rospy, 'wait_for_service'), mock.patch.object(rospy, 'ServiceProxy', return_value=get):
                node._load_rc_calibration()
                self.assertEqual(node.rc_calibration['pitch'], (4, 1100, 1510, 1900, False))
                node.rc_channels = (1500, 1510, 1500, 1500, 1900, 1500, 1510)
                self.assertEqual(node._calibrated_rc_fraction('pitch'), 1)
                values['RC5_REV'] = -1
                node._load_rc_calibration()
                self.assertEqual(node._calibrated_rc_fraction('pitch'), -1)
                values['RC_MAP_PITCH'] = 2
                with self.assertRaises(ValueError):
                    node._load_rc_calibration()
                values['RC_MAP_PITCH'] = 0
                with self.assertRaises(ValueError):
                    node._load_rc_calibration()

        def test_ceiling_correction_reaches_both_output_kinds_without_changing_thrust(self):
            for kind in (Candidate.KIND_VERTICAL_VELOCITY, Candidate.KIND_ATTITUDE_THRUST):
                with self.subTest(kind=kind):
                    node, _ = self.fixture()
                    node.odom = Odometry()
                    node.odom.pose.pose.orientation.w = 1
                    node.odom.twist.twist.linear.z = -.1
                    node.odom_timeout_s = .5
                    node.odom_twist_in_child_frame = True
                    node.hover_thrust = .49
                    node.vertical_speed_kp = .15
                    node.max_velocity_z_mps = .3
                    node.min_thrust, node.max_thrust = .1, .85
                    node.local_frame_id = 'map'
                    node.attitude_publisher = mock.Mock()
                    candidate = Candidate(source=Candidate.SOURCE_CEILING, kind=kind,
                                          velocity_z_enu_mps=.1, attitude_setpoint=Quaternion(w=1), thrust_normalized=.52)
                    for i in range(1, 11):
                        now = self.tick(node, 10 + i * .1)
                        node.odom_at = now
                        result = node._publish_candidate(now, candidate)
                    self.assertEqual(result, node.OUTPUT_ATTITUDE_THRUST)
                    target = node.attitude_publisher.publish.call_args.args[0]
                    self.assertAlmostEqual(target.thrust, .52)  # .49 + .15 * (.1 - (-.1))
                    self.assertGreater(abs(target.orientation.x), .01)
                    self.assertGreater(abs(target.orientation.y), .01)
                    self.assertEqual(node.rc_yaw_rad, 0)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_rc_coordination_cases():
    """Manual trim/position control coordination, with mocked ROS transports."""
    import copy
    import math
    import unittest
    from dataclasses import replace
    from unittest import mock

    import rospy
    from geometry_msgs.msg import Quaternion
    from mavros_msgs.msg import AttitudeTarget
    from std_msgs.msg import UInt8
    from px4_wall_ceiling_control.msg import CeilingRcAssist, CeilingAttachmentStatus as S, AttachmentControlCandidate as C
    from px4_wall_ceiling_control.domain.ceiling_motion import CeilingMotionController, CeilingMotionSettings
    fixtures = _ceiling_motion_cases()
    rc_fixtures = _ceiling_rc_assist_cases()


    def at(seconds):
        return rospy.Time.from_sec(seconds)


    class ManualCoordinationTests(unittest.TestCase):
        def setUp(self):
            self.fx = fixtures.CeilingMotionLifecycleTests()
            self.fx.setUp(); self.addCleanup(self.fx.doCleanups)
            self.fx.takeover()
            self.n = self.fx.n
            self.n.rc_manual_coordination_enabled = True

        def feedback(self, active=False, trim=0., valid=True):
            n = self.n
            message = CeilingRcAssist(maneuver_id=n.motion_id, control_sequence=n.motion_sequence,
                control_phase=n.state, input_valid=valid, stick_active=active,
                roll_trim_rad=trim, pitch_trim_rad=-trim)
            message.header.stamp = rospy.Time.now()
            message.candidate_stamp = n.control_candidate_publisher.publish.call_args.args[0].header.stamp
            n._on_ceiling_rc_assist(message)
            return message

        def tick(self, active=False, trim=0., **kw):
            self.feedback(active, trim)
            return self.fx.feed(dt=.05, **kw)

        def test_manual_input_clears_integral_blends_pull_and_keeps_original_reference(self):
            self.n.motion_controller.horizontal.integral = (.10, -.10)
            for _ in range(10):
                status = self.tick(active=True, trim=.01, x=.20)
            self.assertTrue(status.rc_manual_active)
            self.assertTrue(status.rc_manual_feedback_ready)
            self.assertAlmostEqual(status.rc_position_weight, .25)
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))
            self.assertEqual(self.n.motion_controller.xy, (0., 0.))
            self.assertLess(self.n.motion_controller.horizontal.acceleration[0], 0.)
            self.assertFalse(self.n._ceiling_manual_settled())

        def test_centering_blends_back_before_integrator_can_resume(self):
            for _ in range(10): self.tick(active=True)
            weight = self.n.motion_rc_weight
            status = self.tick()
            self.assertGreater(status.rc_position_weight, weight)
            self.assertLess(status.rc_position_weight, 1.)
            self.assertFalse(self.n._ceiling_manual_settled())
            for _ in range(10): status = self.tick()
            self.assertAlmostEqual(status.rc_position_weight, 1.)
            self.assertTrue(self.n._ceiling_manual_settled())
            self.assertEqual(self.n.motion_controller.xy, (0., 0.))

        def test_integral_stays_frozen_until_manual_blend_finishes(self):
            for active, count in ((True, 12), (False, 5), (False, 20)):
                for _ in range(count):
                    output = AttitudeTarget(thrust=.53, orientation=Quaternion(w=1.))
                    output.header.stamp = rospy.Time.now()
                    self.n._on_ceiling_owner(UInt8(data=1))
                    self.n._on_ceiling_output(output)
                    self.tick(active=active, x=.20)
                    if not self.n._ceiling_manual_settled():
                        self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))
            self.assertTrue(self.n._ceiling_manual_settled())
            self.assertLess(self.n.motion_controller.horizontal.integral[0], 0.)

        def test_residual_trim_counts_as_manual_after_stick_centering(self):
            status = self.tick(active=False, trim=math.radians(.10))
            self.assertTrue(status.rc_manual_active)
            self.assertFalse(self.n._ceiling_manual_settled())

        def test_drift_warning_restores_full_position_pull_without_rebasing(self):
            for _ in range(10): self.tick(active=True, x=.20)
            for _ in range(10): status = self.tick(active=True, x=.35)
            self.assertAlmostEqual(status.rc_position_weight, 1.)
            self.assertEqual(self.n.motion_controller.xy, (0., 0.))
            self.assertEqual(self.n.motion_controller.horizontal.integral, (0., 0.))

        def test_stale_feedback_restores_pull_and_cannot_qualify_as_settled(self):
            for _ in range(10): self.tick(active=True)
            for _ in range(15): status = self.fx.feed(dt=.05)
            self.assertFalse(status.rc_manual_feedback_ready)
            self.assertAlmostEqual(status.rc_position_weight, 1.)
            self.assertFalse(self.n._ceiling_manual_settled())

        def test_invalid_rc_cannot_qualify_as_settled(self):
            self.feedback(valid=False)
            status = self.fx.feed(dt=.05)
            self.assertFalse(status.rc_manual_feedback_ready)
            self.assertFalse(self.n._ceiling_manual_settled())

        def test_feedback_rejects_other_attempt_phase_future_sequence_and_stale_source(self):
            original = self.feedback(active=True)
            for field, value in [('maneuver_id', 'previous'), ('control_phase', S.STATE_SURFACE_HOLD),
                                 ('control_sequence', self.n.motion_sequence+1), ('roll_trim_rad', float('nan'))]:
                message = copy.deepcopy(original); setattr(message, field, value)
                self.n._on_ceiling_rc_assist(message)
                self.assertIs(self.n.motion_rc_feedback, original)
            for future in (False, True):
                message = copy.deepcopy(original)
                message.header.stamp = at(self.fx.clock+(.01 if future else -1.))
                self.n._on_ceiling_rc_assist(message)
                self.assertIs(self.n.motion_rc_feedback, original)
            message = copy.deepcopy(original); message.candidate_stamp = at(self.fx.clock-1.)
            self.n._on_ceiling_rc_assist(message)
            self.assertIs(self.n.motion_rc_feedback, original)

        def test_feedback_replay_cannot_refresh_receipt_age(self):
            original = self.feedback()
            receipt = self.n.motion_rc_feedback_at
            self.fx.clock += .10
            self.n._on_ceiling_rc_assist(original)
            self.assertEqual(self.n.motion_rc_feedback_at, receipt)

        def test_recovery_needs_centered_feedback_and_fresh_stability_samples(self):
            self.n.rc_manual_coordination_enabled = False
            self.fx.hold()
            self.n.detach_requested = True
            self.fx.feed(distance=.055)
            self.fx.feed(distance=.6, drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            self.n.rc_manual_coordination_enabled = True
            for _ in range(20): status = self.tick(active=True, distance=.6, drop=.51)
            self.assertFalse(status.recovery_ready)
            for _ in range(5): status = self.tick(distance=.6, drop=.51)
            self.assertFalse(status.recovery_ready)
            for _ in range(22): status = self.tick(distance=.6, drop=.51)
            self.assertTrue(status.recovery_ready)

        def test_recovery_lock_keeps_manual_trim_xy_control_and_height_reference(self):
            self.n.rc_manual_coordination_enabled = False
            self.fx.hold(); self.n.detach_requested = True
            self.fx.feed(distance=.055)
            for _ in range(12): status = self.fx.feed(distance=.6, drop=.51)
            self.assertTrue(status.recovery_attitude_locked)
            height, stamp = self.n.motion_recovery_height, status.recovery_lock_time
            self.n.rc_manual_coordination_enabled = True
            for _ in range(12): status = self.tick(active=True, trim=.01, distance=.6, drop=.51, x=.20, y=.10, vx=.1)
            self.assertTrue(status.rc_manual_active)
            self.assertFalse(status.recovery_ready)
            self.assertFalse(self.n._build_control_candidate(status).ceiling_rc_assist_blocked)
            self.assertLess(self.n.motion_controller.horizontal.acceleration[0], 0.)
            self.assertEqual(self.n.motion_controller.xy, (.20, .10))
            self.assertEqual(self.n.motion_recovery_height, height)
            self.assertEqual(status.recovery_lock_time, stamp)
            self.assertTrue(status.keep_ownership)
            # Centered sticks first brake residual motion, then hold the new endpoint.
            for _ in range(12): status = self.tick(distance=.6, drop=.51, x=.23, y=.12, vx=.25)
            self.assertTrue(self.n.motion_recovery_xy_adjusting)
            self.assertFalse(status.recovery_ready)
            for _ in range(25): status = self.tick(distance=.6, drop=.51, x=.26, y=.13)
            self.assertTrue(status.recovery_ready)
            self.assertEqual(self.n.motion_controller.xy, (.26, .13))
            self.assertFalse(self.n.motion_recovery_xy_adjusting)
            self.assertEqual(self.n.motion_recovery_height, height)
            # Invalid RC must not move the reference or authorize handover.
            self.feedback(active=True, valid=False)
            status = self.fx.feed(dt=.05, distance=.6, drop=.51, x=.28, y=.14)
            self.assertEqual(self.n.motion_controller.xy, (.26, .13))
            self.assertFalse(status.recovery_ready)

        def test_detach_blocks_rc_trim_throughout_descent_and_restores_in_recovery(self):
            self.n.rc_manual_coordination_enabled = False
            self.fx.hold(); self.n.detach_requested = True
            status = self.fx.feed(distance=.055)
            early = self.n._build_control_candidate(status)
            self.assertFalse(self.n.motion_contact_released)
            self.assertTrue(early.ceiling_rc_assist_blocked)
            self.assertFalse(early.horizontal_velocity_active)
            self.assertTrue(early.ceiling_contact_envelope)
            mux, mux_now = rc_fixtures.CeilingRcAssistTest().fixture()
            self.assertEqual(mux._rc_limits(mux_now, C.SOURCE_CEILING, early), (0.0, 0.0))
            for _ in range(5): status = self.fx.feed(distance=.15, drop=.1)
            released = self.n._build_control_candidate(status)
            self.assertTrue(self.n.motion_contact_released)
            self.assertTrue(released.ceiling_rc_assist_blocked)
            self.assertFalse(released.horizontal_velocity_active)
            self.assertFalse(released.ceiling_contact_envelope)
            self.assertEqual(mux._rc_limits(mux_now, C.SOURCE_CEILING, released), (0.0, 0.0))
            status = self.fx.feed(distance=.60, drop=.51)
            self.assertEqual(self.n.state, S.STATE_RECOVERY_HOVER)
            recovery = self.n._build_control_candidate(status)
            self.assertFalse(recovery.ceiling_rc_assist_blocked)
            self.assertTrue(recovery.horizontal_velocity_active)
            self.assertEqual(mux._rc_limits(mux_now, C.SOURCE_CEILING, recovery),
                             (math.radians(mux.rc_free_max_angle_deg),)*2)

        def test_abort_blocks_trim_and_retains_existing_fault_support(self):
            self.n._enter_state(S.STATE_ABORT, rospy.Time.now(), 'test abort')
            status = self.fx.feed()
            candidate = self.n._build_control_candidate(status)
            self.assertTrue(candidate.ceiling_rc_assist_blocked)
            self.assertFalse(candidate.ceiling_abort_land_requested)
            self.assertTrue(status.keep_ownership)


    class ManualControllerTests(unittest.TestCase):
        def test_reduced_position_pull_keeps_velocity_damping(self):
            s = CeilingMotionSettings()
            automatic, manual = CeilingMotionController(s), CeilingMotionController(s)
            for c in (automatic, manual): c.capture((0., 0.), 0., (0., 0., 1.), .53)
            for _ in range(30):
                automatic.attitude((.2, 0.), (0., 0.), .05)
                manual.attitude((.2, 0.), (0., 0.), .05, position_weight=.25)
            self.assertAlmostEqual(manual.horizontal.target[0], automatic.horizontal.target[0]*.25)
            manual.attitude((.05, 0.), (.15, 0.), .05, position_weight=.25)
            self.assertLess(manual.horizontal.acceleration[0], 0.)

        def test_invalid_manual_parameters_are_rejected(self):
            for values in ({'rc_manual_position_weight': 1.1}, {'rc_manual_blend_s': 0.},
                           {'rc_manual_feedback_timeout_s': float('nan')}):
                with self.assertRaises(ValueError): replace(CeilingMotionSettings(), **values)


    class ManualOutputTests(unittest.TestCase):
        def test_atomic_block_gate_clears_calibrated_trim(self):
            n, now = rc_fixtures.CeilingRcAssistTest().fixture()
            n.rc_roll_rad = n.rc_pitch_rad = .02
            candidate = C(source=C.SOURCE_CEILING, phase_valid=True, control_phase=S.STATE_DETACH,
                          ceiling_rc_assist_blocked=True)
            base = Quaternion(w=1.)
            self.assertEqual(n._assisted_attitude(now, base, C.SOURCE_CEILING, candidate), base)
            self.assertEqual((n.rc_roll_rad, n.rc_pitch_rad), (0., 0.))

        def test_feedback_matches_actual_published_candidate_and_rejection_publishes_none(self):
            fx = fixtures.CeilingFinalOutputTests(); fx.setUp(); self.addCleanup(fx.doCleanups)
            n, candidate = fx.n, fx.c
            n.ceiling_rc_feedback_publisher = mock.Mock()
            n._on_ceiling_candidate(candidate)
            n._publish_candidate(fx.now, candidate)
            feedback = n.ceiling_rc_feedback_publisher.publish.call_args.args[0]
            self.assertEqual(feedback.maneuver_id, candidate.maneuver_id)
            self.assertEqual(feedback.control_sequence, candidate.control_sequence)
            self.assertEqual(feedback.candidate_stamp, candidate.header.stamp)
            self.assertTrue(feedback.input_valid)  # Assist disabled is known zero input.
            self.assertFalse(feedback.stick_active)
            n.ceiling_rc_feedback_publisher.reset_mock()
            n.ceiling_candidate_snapshot = (candidate, at(9.))
            n._publish_candidate(fx.now, candidate)
            n.ceiling_rc_feedback_publisher.publish.assert_not_called()

        def test_feedback_reports_both_stick_and_decaying_trim(self):
            n, now = rc_fixtures.CeilingRcAssistTest().fixture()
            n.ceiling_rc_feedback_publisher = mock.Mock()
            candidate = C(source=C.SOURCE_CEILING, phase_valid=True, control_phase=S.STATE_APPROACH,
                          maneuver_id='ceiling-test', control_sequence=1)
            candidate.header.stamp = now
            n._assisted_attitude(now, Quaternion(w=1.), C.SOURCE_CEILING, candidate)
            target = mock.Mock(); target.header.stamp = now
            n._publish_ceiling_rc_feedback(candidate, target)
            feedback = n.ceiling_rc_feedback_publisher.publish.call_args.args[0]
            self.assertTrue(feedback.input_valid)
            self.assertTrue(feedback.stick_active)
            n.rc_channels = (1500, 1500, 9999, 9999)
            n.rc_roll_rad = .01
            n._publish_ceiling_rc_feedback(candidate, target)
            feedback = n.ceiling_rc_feedback_publisher.publish.call_args.args[0]
            self.assertFalse(feedback.stick_active)
            self.assertEqual(feedback.roll_trim_rad, .01)
    return SimpleNamespace(**locals())


@lru_cache(maxsize=None)
def _ceiling_wall_console_cases():
    """Exercise real HTTP requests against a fake flight runtime; never send flight commands."""
    import http.client
    import json
    from pathlib import Path
    import sys
    import tempfile
    import threading
    import time
    from types import SimpleNamespace
    import unittest
    from unittest import mock

    # Keep Catkin's relay package ahead of the source-only fallback: it exposes msg/ and srv/.
    sys.path.append(str(Path(__file__).resolve().parents[1]/"src"))
    from px4_wall_ceiling_control.ceiling_wall_console.server import Application, Sessions, ThreadingHTTPServer
    from px4_wall_ceiling_control.ceiling_wall_console.transport import backend
    from px4_wall_ceiling_control.shared_bridge import SharedBridge


    class FakeRuntime:
        def __init__(self):
            self.state = backend.ConsoleState()
            self.commands = []
            self.gate = None
            self.entered = threading.Event()
        def ceiling(self):
            self.commands.append("ceiling")
            self.entered.set()
            if self.gate:
                self.gate.wait(3)
            return {"message":"fake accepted"}
        def start(self, config):
            self.commands.append("start")
            self.state.config=config
            return {"message":"fake start"}
        def wall(self):
            self.commands.append('wall')
            return {"message":"fake wall"}
        def select_rc_mode(self, config):
            self.commands.append(("select_rc_mode", config["mode"]))
            return {"message": "fake selection"}
        def detach(self):
            self.commands.append('detach')
            return {"message":"fake detach"}
        def cancel_wait(self):
            self.commands.append('cancel_wait')
            return {"message":"fake cancel"}
        def ceiling_detach(self):
            self.commands.append('ceiling_detach')
            return {'message': 'fake ceiling detach'}
        def ceiling_handover(self, config):
            self.commands.append(("ceiling_handover", config["recovery_lock_time"]))
            return {"message": "fake handover acknowledgement"}
        def stop(self, config):
            self.commands.append('stop')
            return {'message': 'fake stop'}
        def repair_mavros(self,config):
            if config.get('grounded_confirmed') is not True:
                raise ValueError('Missing ground confirmation')
            self.commands.append('repair_mavros')
            return {"message":"fake repair"}


    class HTTPTests(unittest.TestCase):
        def test_ceiling_handover_route_requires_control_and_forwards_recovery_timestamp(self):
            cookie, token = self.login("pilot")
            data = {"recovery_lock_time": 12.5}
            self.assertEqual(self.request("/api/ceiling-handover", data, cookie, token)[0], 409)
            self.assertEqual(self.request("/api/acquire", {}, cookie, token)[0], 200)
            self.assertEqual(self.request("/api/ceiling-handover", data, cookie, token)[0], 200)
            self.assertEqual(self.runtime.commands, [("ceiling_handover", 12.5)])

        def test_ch12_selection_reaches_controller_without_starting_an_action(self):
            cookie, token = self.login("pilot")
            data = {"mode": "incline"}
            self.assertEqual(self.request("/api/select-rc-mode", data, cookie, token)[0], 409)
            self.assertEqual(self.request("/api/acquire", {}, cookie, token)[0], 200)
            self.assertEqual(self.request("/api/select-rc-mode", data, cookie, token)[0], 200)
            self.assertEqual(self.runtime.commands, [("select_rc_mode", "incline")])

        def test_retired_fixed_height_endpoint_cannot_dispatch(self):
            cookie, token = self.login('pilot')
            self.request('/api/acquire', {}, cookie, token)
            self.assertEqual(self.request('/api/set-range-height', {}, cookie, token)[0], 404)
            self.assertEqual(self.runtime.commands, [])
            self.assertFalse(hasattr(backend.RemoteRuntime, 'set_range_height'))


        def test_real_mode_has_no_mock_scenario_endpoint(self):
            cookie, token = self.login()
            self.request('/api/acquire', {}, cookie, token)
            self.assertEqual(self.request('/api/mock-scenario', {'scenario': 'range_control'}, cookie, token)[0], 404)
            info = self.request('/api/info')[1]
            self.assertEqual(info['app_id'], 'ceiling_wall_console')
            self.assertFalse(info['offline'])
            self.assertEqual(info['login_hint'], '')
            self.assertEqual(self.runtime.commands, [])

        def test_ceiling_detach_stop_and_new_configuration_are_forwarded_unchanged(self):
            cookie, token = self.login()
            self.request('/api/acquire', {}, cookie, token)
            config = dict(backend.DEFAULT_CONFIG, hover_thrust=.48)
            self.assertEqual(self.request('/api/start', config, cookie, token)[0], 200)
            self.assertEqual(self.runtime.state.config, config)
            self.assertEqual(self.request('/api/ceiling-detach', {}, cookie, token)[0], 200)
            self.assertEqual(self.request('/api/stop', {'grounded_confirmed': True}, cookie, token)[0], 200)
            self.assertEqual(self.runtime.commands, ['start', 'ceiling_detach', 'stop'])

        def setUp(self):
            self.temp=tempfile.TemporaryDirectory()
            self.addCleanup(self.temp.cleanup)
            self.runtime=FakeRuntime()
            broker=SharedBridge(self.runtime)
            self.transports=[]
            runtime=self.runtime
            class FakeTransport:
                def __init__(inner,label):
                    inner.id=str(len(self.transports))
                    broker.connect(inner.id,label)
                    self.transports.append(inner)
                    inner.closed=False
                def status(inner,config):
                    state=runtime.state.snapshot()
                    state.update(session=dict(broker.metadata(inner.id),feedback_live=True),ssh={"connected":True})
                    return state
                def request(inner,action,config=None):
                    return broker.request(inner.id,action,config)
                def close(inner):
                    inner.closed=True
                    broker.disconnect(inner.id)
            args=SimpleNamespace(access_code=self.temp.name+'/code',settings=self.temp.name+'/settings.json',public_host=[],port=0)
            self.app=Application(args,FakeTransport)
            self.http=ThreadingHTTPServer(('127.0.0.1',0),self.app.handler())
            args.port=self.http.server_port
            self.host='127.0.0.1:'+str(args.port)
            self.thread=threading.Thread(target=self.http.serve_forever,daemon=True)
            self.thread.start()
            self.addCleanup(self.http.server_close)
            self.addCleanup(self.http.shutdown)

        def request(self,path='/',data=None,cookie=None,token=None,origin=True,host=None):
            connection=http.client.HTTPConnection('127.0.0.1',self.http.server_port,timeout=5)
            headers={'Host':host or self.host}
            if cookie:headers['Cookie']=cookie
            if token:headers['X-Console-Token']=token
            if data is not None:
                headers['Content-Type']='application/json'
                if origin:headers['Origin']='http://'+self.host if origin is True else origin
            connection.request('POST' if data is not None else 'GET',path,json.dumps(data) if data is not None else None,headers)
            result=connection.getresponse();body=result.read();status=result.status;response_headers=dict(result.getheaders());connection.close()
            if response_headers.get('Content-Type','').startswith('application/json'):
                body=json.loads(body)
            return status,body,response_headers

        def login(self,label='test'):
            status,body,headers=self.request('/api/login',{'code':self.app.code,'label':label})
            self.assertEqual(status,200,body)
            cookie=headers['Set-Cookie'].split(';')[0]
            self.assertIn('HttpOnly',headers['Set-Cookie']);self.assertIn('SameSite=Strict',headers['Set-Cookie'])
            status,body,_=self.request('/api/status',cookie=cookie)
            return cookie,body['token']

        def test_public_page_is_login_and_telemetry_requires_login(self):
            status,body,_=self.request();self.assertEqual(status,200);self.assertIn('选择控制台地址'.encode(),body)
            self.assertIn('输入访问码'.encode(),self.request('/login')[1])
            self.assertEqual(self.request('/api/status')[0],401)
            self.assertEqual(self.request('/api/acquire',{})[0],401)
            self.assertEqual(self.transports,[])
            cookie,token=self.login()
            self.assertIn('一键启动顶吸'.encode(),self.request(cookie=cookie)[1])

        def test_bad_code_origin_host_and_csrf_rejected(self):
            self.assertEqual(self.request('/api/login',{'code':'wrong'})[0],401)
            self.assertEqual(self.request('/api/login',{'code':self.app.code},origin='http://evil.test')[0],403)
            self.assertEqual(self.request('/api/login',{'code':self.app.code},origin=False)[0],403)
            self.assertEqual(self.request(host='evil.test:'+str(self.http.server_port))[0],403)
            cookie,token=self.login()
            self.assertEqual(self.request('/api/acquire',{},cookie,'bad')[0],403)
            self.assertEqual(self.runtime.commands,[])

        def test_two_devices_do_not_share_control_or_token(self):
            a,at=self.login('phone');b,bt=self.login('computer')
            self.assertNotEqual(at,bt)
            self.assertEqual(self.request('/api/acquire',{},a,at)[0],200)
            self.assertTrue(self.request('/api/status',cookie=a)[1]['session']['control'])
            self.assertFalse(self.request('/api/status',cookie=b)[1]['session']['control'])
            self.assertEqual(self.request('/api/acquire',{},b,bt)[0],409)
            self.assertEqual(self.request('/api/ceiling',{},b,bt)[0],409)
            self.assertEqual(self.request('/api/ceiling',{},b,at)[0],403)
            self.assertEqual(self.runtime.commands,[])
            self.assertEqual(self.request('/api/ceiling',{},a,at)[0],200)
            self.assertEqual(self.runtime.commands,['ceiling'])
            self.assertEqual(self.request('/api/release',{},a,at)[0],200)
            self.assertEqual(self.request('/api/acquire',{},b,bt)[0],200)

        def test_concurrent_commands_are_not_dispatched_twice(self):
            cookie,token=self.login();self.request('/api/acquire',{},cookie,token)
            self.runtime.gate=threading.Event()
            thread=threading.Thread(target=lambda:self.request('/api/ceiling',{},cookie,token))
            thread.start()
            self.assertTrue(self.runtime.entered.wait(1))
            try:self.assertEqual(self.request('/api/ceiling',{},cookie,token)[0],409)
            finally:self.runtime.gate.set();thread.join(3)
            self.assertEqual(self.runtime.commands,['ceiling'])

        def test_config_is_validated_and_saved_after_dispatch(self):
            cookie,token=self.login();self.request('/api/acquire',{},cookie,token)
            self.assertEqual(self.request('/api/start',{'hover_thrust':99},cookie,token)[0],409)
            self.assertEqual(self.runtime.commands,[])
            self.assertEqual(self.request('/api/start',dict(backend.DEFAULT_CONFIG),cookie,token)[0],200)
            self.assertEqual(json.loads(self.app.settings.read_text()),backend.DEFAULT_CONFIG)

        def test_login_rate_limit_and_access_code_permissions(self):
            for _ in range(10):self.assertEqual(self.request('/api/login',{'code':'wrong'})[0],401)
            self.assertEqual(self.request('/api/login',{'code':self.app.code})[0],429)
            self.assertEqual(Path(self.app.args.access_code).stat().st_mode & 0o777,0o600)

        def test_icons_manifest_and_unknown_actions(self):
            for path in ['/connect','/connect.js','/manifest.webmanifest','/icon.svg','/icon-192.png','/icon-512.png','/login.js','/style.css','/app.js']:
                self.assertEqual(self.request(path)[0],200,path)
            cookie,token=self.login()
            self.assertEqual(self.request('/api/arbitrary',{},cookie,token)[0],404)

        def test_both_console_addresses_are_accepted_and_login_keeps_existing_identity(self):
            self.app.hosts.update(['172.20.10.2','10.187.58.66'])
            for host in ['172.20.10.2','10.187.58.66']:
                self.assertEqual(self.request('/connect',host=host+':'+str(self.http.server_port))[0],200)
            cookie,token=self.login()
            self.assertIn('一键启动顶吸'.encode(),self.request('/login',cookie=cookie)[1])
            self.assertEqual(len(self.transports),1)

        def test_wall_actions_require_control_and_pause_is_per_device(self):
            a,at=self.login('phone');b,bt=self.login('computer')
            for path in ['/api/wall','/api/detach','/api/cancel-wait']:
                self.assertEqual(self.request(path,{},b,bt)[0],409)
            self.assertEqual(self.runtime.commands,[])
            self.assertEqual(self.request('/api/acquire',{},a,at)[0],200)
            self.assertEqual(self.request('/api/push',{'enabled':False},a,at)[0],200)
            self.assertFalse(self.request('/api/status',cookie=a)[1]['session']['push'])
            self.assertTrue(self.request('/api/status',cookie=b)[1]['session']['push'])
            self.assertEqual(self.request('/api/wall',{},a,at)[0],409)
            self.assertEqual(self.request('/api/push',{'enabled':True},a,at)[0],200)
            for path in ['/api/wall','/api/detach','/api/cancel-wait']:
                self.assertEqual(self.request(path,{},a,at)[0],200)
            self.assertEqual(self.runtime.commands,['wall','detach','cancel_wait'])

        def test_removed_takeover_endpoint_and_ui_never_dispatch(self):
            cookie, token = self.login('pilot')
            self.assertEqual(self.request('/api/rc-takeover', {}, cookie, token)[0], 404)
            self.request('/api/acquire', {}, cookie, token)
            self.assertEqual(self.request('/api/rc-takeover', {}, cookie, token)[0], 404)
            html = self.request(cookie=cookie)[1]
            script = self.request('/app.js')[1]
            self.assertNotIn(b'id="rcTakeover"', html)
            self.assertNotIn('一键遥控接管'.encode(), html)
            self.assertNotIn(b'/api/rc-takeover', script)
            self.assertNotIn(b'takeoverView', script)
            self.assertEqual(self.runtime.commands, [])

        def test_pause_payload_requires_boolean(self):
            cookie,token=self.login()
            for bad in [{},{'enabled':'false'},{'enabled':0}]:
                self.assertEqual(self.request('/api/push',bad,cookie,token)[0],409)
            self.assertTrue(self.request('/api/status',cookie=cookie)[1]['session']['push'])

        def test_ground_recovery_has_its_own_http_request_lock(self):
            cookie, token = self.login()
            self.request('/api/acquire', {}, cookie, token)
            item = self.app.sessions.get(cookie)
            item['lock'].acquire()
            try:
                self.assertEqual(self.request('/api/stop', {'grounded_confirmed':True}, cookie, token)[0], 409)
                self.assertEqual(self.request('/api/repair-mavros', {'grounded_confirmed':True}, cookie, token)[0], 200)
            finally:
                item['lock'].release()
            self.assertEqual(self.runtime.commands, ['repair_mavros'])

        def test_mavros_repair_requires_confirmation_and_preserves_healthy_owner(self):
            cookie,token=self.login()
            self.assertEqual(self.request('/api/repair-mavros',{},cookie,token)[0],409)
            self.assertEqual(self.request('/api/repair-mavros',{'grounded_confirmed':True},cookie,token)[0],200)
            self.assertEqual(self.runtime.commands,['repair_mavros'])
            self.runtime.commands.clear()
            self.assertEqual(self.request('/api/acquire',{},cookie,token)[0],200)
            self.assertEqual(self.request('/api/repair-mavros',{'grounded_confirmed':True},cookie,token)[0],200)
            self.assertEqual(self.runtime.commands,['repair_mavros'])


    class ConsoleTransportTests(unittest.TestCase):

        def test_removed_takeover_action_never_reaches_shared_backend(self):
            from px4_wall_ceiling_control.ceiling_wall_console.transport import BridgeTransport
            transport = BridgeTransport.__new__(BridgeTransport)
            with mock.patch.object(backend.SSHTransport, 'request') as dispatch:
                with self.assertRaises(ValueError):
                    transport.request('rc_takeover')
                dispatch.assert_not_called()


    class SessionTests(unittest.TestCase):
        def test_idle_session_closes_its_bridge_and_requires_login(self):
            now=[0.0]
            class Fake:
                def __init__(self,label):self.closed=False
                def close(self):self.closed=True
            sessions=Sessions(Fake,clock=lambda:now[0])
            identifier=sessions.create('phone');item=sessions.get('ceiling_wall_console_session='+identifier)
            now[0]=181
            self.assertIsNone(sessions.get('ceiling_wall_console_session='+identifier))
            self.assertTrue(item['transport'].closed)


    class MockHTTPTests(unittest.TestCase):
        request = HTTPTests.request
        login = HTTPTests.login

        def setUp(self):
            from px4_wall_ceiling_control.ceiling_wall_console import server
            self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
            args = SimpleNamespace(access_code=self.temp.name+'/code', settings=self.temp.name+'/settings.json',
                                   public_host=[], port=0, bridge='mock')
            with mock.patch.object(server, 'BridgeTransport', side_effect=AssertionError('real transport in mock mode')), \
                 mock.patch.object(server.subprocess, 'Popen', side_effect=AssertionError('process in mock mode')), \
                 mock.patch.object(server.subprocess, 'check_output', side_effect=AssertionError('process in mock mode')):
                self.app = Application(args)
            self.http = ThreadingHTTPServer(('127.0.0.1', 0), self.app.handler())
            args.port = self.http.server_port
            self.host = '127.0.0.1:'+str(args.port)
            thread = threading.Thread(target=self.http.serve_forever, daemon=True); thread.start()
            self.addCleanup(self.http.server_close); self.addCleanup(self.http.shutdown)
            self.cookie, self.token = self.login('offline pilot')
            self.assertEqual(self.request('/api/acquire', {}, self.cookie, self.token)[0], 200)

        def choose(self, scenario):
            status, reply, _ = self.request('/api/mock-scenario', {'scenario': scenario}, self.cookie, self.token)
            self.assertEqual(status, 200, reply)
            return self.request('/api/status', cookie=self.cookie)[1]

        def test_mock_never_writes_real_settings_or_access_code(self):
            self.assertEqual(self.app.code, 'offline')
            status, reply, _ = self.request('/api/start', dict(backend.DEFAULT_CONFIG), self.cookie, self.token)
            self.assertEqual(status, 200, reply)
            self.assertFalse(Path(self.app.args.settings).exists())
            self.assertFalse(Path(self.app.args.access_code).exists())
            snapshot = self.request('/api/status', cookie=self.cookie)[1]
            self.assertFalse(snapshot['status']['state']['value']['armed'])

        def test_all_scenarios_are_finite_json_and_keep_same_session_owner(self):
            from px4_wall_ceiling_control.ceiling_wall_console.mock import SCENARIOS
            for scenario in SCENARIOS:
                snapshot = self.choose(scenario)
                self.assertTrue(snapshot['offline'])
                self.assertTrue(snapshot['session']['control'])
                self.assertEqual(snapshot['mock_scenario'], scenario)
                json.dumps(snapshot, allow_nan=False)


        def test_observer_and_paused_controller_cannot_change_scenarios(self):
            b, bt = self.login('offline observer')
            self.assertEqual(self.request('/api/mock-scenario', {'scenario': 'wall_hold'}, b, bt)[0], 409)
            self.request('/api/push', {'enabled': False}, self.cookie, self.token)
            self.assertEqual(self.request('/api/mock-scenario', {'scenario': 'wall_hold'}, self.cookie, self.token)[0], 409)
            self.assertTrue(self.request('/api/status', cookie=b)[1]['session']['feedback_live'])

        def test_stale_and_disconnected_frames_cannot_authorize_actions(self):
            for scenario in ('stale', 'disconnected'):
                snapshot = self.choose(scenario)
                self.assertFalse(snapshot['session']['feedback_live'])
                for action in ('wall', 'detach', 'ceiling'):
                    self.assertEqual(self.request('/api/'+action, {}, self.cookie, self.token)[0], 409)
            self.assertTrue(self.choose('range_control')['session']['feedback_live'])

        def test_removed_takeover_has_no_offline_route_or_scenario(self):
            from px4_wall_ceiling_control.ceiling_wall_console.mock import SCENARIOS, MockRuntime
            self.assertNotIn('rc_takeover', SCENARIOS)
            self.assertFalse(hasattr(MockRuntime, 'rc_takeover'))
            self.choose('range_fault')
            self.assertEqual(self.request('/api/rc-takeover', {}, self.cookie, self.token)[0], 404)
            self.assertEqual(self.request('/api/status', cookie=self.cookie)[1]['mock_scenario'], 'range_fault')
            self.assertEqual(self.request('/api/mock-scenario', {'scenario': 'rc_takeover'}, self.cookie, self.token)[0], 409)

        def test_original_ceiling_wall_flows_in_mock(self):
            for scenario, path, expected in (
                    ('ceiling_ready', 'ceiling', 'ceiling_approach'),
                    ('ceiling_hold', 'ceiling-detach', 'ceiling_detach'),
                    ('wall_ready', 'wall', 'wall_wait'),
                    ('wall_wait', 'cancel-wait', 'wall_ready'),
                    ('wall_hold', 'detach', 'range_rotating')):
                self.choose(scenario)
                status, reply, _ = self.request('/api/'+path, {}, self.cookie, self.token)
                self.assertEqual(status, 200, (scenario, reply))
                self.assertEqual(self.request('/api/status', cookie=self.cookie)[1]['mock_scenario'], expected)


    class MigrationTests(unittest.TestCase):
        def test_offline_launcher_reopens_matching_preview_and_rejects_real_mode(self):
            import io
            from px4_wall_ceiling_control.ceiling_wall_console.server import open_existing_preview
            args = SimpleNamespace(bridge='mock', open_browser=True, bind='127.0.0.1', port=8791)
            with mock.patch('urllib.request.build_opener') as factory, mock.patch('webbrowser.open') as browser:
                factory.return_value.open.return_value = io.BytesIO(b'{"app_id":"ceiling_wall_console","offline":true}')
                self.assertTrue(open_existing_preview(args))
                browser.assert_called_once_with('http://127.0.0.1:8791/login')
                browser.reset_mock()
                factory.return_value.open.return_value = io.BytesIO(b'{"app_id":"ceiling_wall_console","offline":false}')
                with self.assertRaises(ValueError):
                    open_existing_preview(args)
                browser.assert_not_called()
                args.bridge = 'local'
                self.assertFalse(open_existing_preview(args))

        def test_existing_access_code_and_settings_are_reused_without_copying(self):
            from px4_wall_ceiling_control.ceiling_wall_console.server import configuration_file
            with tempfile.TemporaryDirectory() as directory, mock.patch.object(Path, 'home', return_value=Path(directory)):
                legacy = Path(directory)/'.config/ceiling-launchpad'; legacy.mkdir(parents=True)
                (legacy/'access-code').write_text('test-legacy-code')
                self.assertEqual(configuration_file('access-code'), str(legacy/'access-code'))
                current = Path(directory)/'.config/ceiling_wall_console'; current.mkdir()
                (current/'access-code').write_text('test-new-code')
                self.assertEqual(configuration_file('access-code'), str(current/'access-code'))

        def test_real_transport_uses_existing_single_ros_bridge(self):
            from px4_wall_ceiling_control.ceiling_wall_console.transport import BridgeTransport
            transport = BridgeTransport.__new__(BridgeTransport)
            transport.args = SimpleNamespace(remote_workspace='/root/ros_ws', container='ros1_noetic', bridge='local')
            command = transport.command()
            self.assertEqual(command[:4], ['docker', 'exec', '-i', 'ros1_noetic'])
            self.assertIn('wall_console_server.py --bridge', command[-1])
            self.assertNotIn('roslaunch', command[-1])




    class HostRefreshTests(unittest.TestCase):
        def setUp(self):
            import threading
            from px4_wall_ceiling_control.ceiling_wall_console import server
            self.server = server
            self.app = Application.__new__(Application)
            self.app.args = SimpleNamespace(port=8790)
            self.app.offline = False
            self.app.hosts = {'127.0.0.1', 'localhost', '192.168.2.20'}
            self.app.local_hosts = set()
            self.app.host_refresh_at = None
            self.app.host_lock = threading.Lock()
            self.now = 10.
            clock = mock.patch.object(server.time, 'monotonic', side_effect=lambda: self.now)
            clock.start(); self.addCleanup(clock.stop)
            query = mock.patch.object(server.subprocess, 'check_output', return_value='')
            self.query = query.start(); self.addCleanup(query.stop)

        def test_network_appearing_after_startup_becomes_valid_without_restart(self):
            self.app._refresh_local_hosts()
            self.assertFalse(self.app.valid_host('10.52.56.66:8790'))
            self.query.return_value = '10.52.56.66 172.17.0.1 '
            self.now += 2.1
            self.assertTrue(self.app.valid_host('10.52.56.66:8790'))

        def test_address_change_adds_new_ip_and_removes_old_discovery(self):
            self.query.return_value = '10.52.56.66'
            self.assertTrue(self.app.valid_host('10.52.56.66:8790'))
            self.query.return_value = '10.52.56.67'
            self.now += 2.1
            self.assertFalse(self.app.valid_host('10.52.56.66:8790'))
            self.assertTrue(self.app.valid_host('10.52.56.67:8790'))

        def test_refresh_is_rate_limited_and_configured_hosts_remain_valid(self):
            for _ in range(10):
                self.assertFalse(self.app.valid_host('203.0.113.1:8790'))
            self.assertEqual(self.query.call_count, 1)
            self.assertTrue(self.app.valid_host('192.168.2.20:8790'))
            self.assertTrue(self.app.valid_host('localhost:8790'))

        def test_bad_hosts_ports_and_origins_remain_rejected(self):
            for host in ('evil.test:8790', '10.52.56.66:80', 'u@10.52.56.66:8790',
                         '10.52.56.66:8790/path', '10.52.56.66:8790?q=x',
                         '10.52.56.66:8790#x', '10.52.56.66:bad', ''):
                self.assertFalse(self.app.valid_host(host), host)
            self.query.assert_not_called()

        def test_failed_discovery_fails_closed_and_retries_later(self):
            self.query.return_value = '10.52.56.66'
            self.assertTrue(self.app.valid_host('10.52.56.66:8790'))
            self.query.side_effect = self.server.subprocess.TimeoutExpired('hostname', 2)
            self.now += 2.1
            self.assertFalse(self.app.valid_host('10.52.56.66:8790'))
            self.query.side_effect = None
            self.now += 2.1
            self.assertTrue(self.app.valid_host('10.52.56.66:8790'))

        def test_ipv6_and_bad_discovery_tokens_do_not_hide_valid_ipv4(self):
            self.query.return_value = 'bad ::1 0.0.0.0 224.0.0.1 10.52.56.66'
            self.assertTrue(self.app.valid_host('10.52.56.66:8790'))
            self.assertFalse(self.app.valid_host('0.0.0.0:8790'))
            self.assertFalse(self.app.valid_host('224.0.0.1:8790'))

        def test_mock_mode_never_queries_or_accepts_discovered_network_hosts(self):
            self.app.offline = True
            self.app._refresh_local_hosts()
            self.assertFalse(self.app.valid_host('10.52.56.66:8790'))
            self.query.assert_not_called()
    return SimpleNamespace(**locals())

if __name__ == "__main__" and "--console-only" in sys.argv:
    sys.argv.remove("--console-only")
    globals().update(_test_classes(_ceiling_wall_console_cases))
    unittest.main()

globals().update(
    _test_classes(
        _ceiling_approach_timeout_cases,
        _ceiling_baseline_tuning_cases,
        _ceiling_ch12_handover_cases,
        _ceiling_closed_loop_ascent_cases,
        _ceiling_console_flow_cases,
        _ceiling_detach_height_velocity_cases,
        _ceiling_entry_ownership_cases,
        _ceiling_fault_land_cases,
        _ceiling_flow_ascent_cases,
        _ceiling_fused_height_cases,
        _ceiling_hold_abort_cases,
        _ceiling_hold_link_guard_cases,
        _ceiling_motion_cases,
        _ceiling_owner_confirmation_cases,
        _ceiling_rc_assist_cases,
        _ceiling_rc_coordination_cases,
        _ceiling_wall_console_cases,
    )
)

if __name__ == "__main__":
    unittest.main()
