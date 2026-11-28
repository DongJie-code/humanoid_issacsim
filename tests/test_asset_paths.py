import unittest
from scenarios.registry import ROOT, load_registry
from scenarios.transport.machine_loading import MachineLoadingState as S, MachineLoadingStateMachine


class AssetAndMachineTest(unittest.TestCase):
    def test_machine_requires_grasp_processing_and_settled_output(self):
        sm=MachineLoadingStateMachine()
        self.assertEqual(sm.get_target_pose(),sm.stations['raw'])
        with self.assertRaises(ValueError):sm.step({'completed_state':S.LIFT_RAW_PART,'attached':True})
        for state in list(S)[1:list(S).index(S.LIFT_RAW_PART)]:
            sm.step({'completed_state':state})
        with self.assertRaisesRegex(ValueError,'grasped'):
            sm.step({'completed_state':S.LIFT_RAW_PART})
        sm.step({'completed_state':S.LIFT_RAW_PART,'attached':True})
        self.assertFalse(sm.is_success())
        sm.fail('lost balance')
        self.assertTrue(sm.is_failure())
        self.assertEqual(sm.failure_reason,'lost balance')
        sm.reset()
        self.assertEqual(sm.current_state,S.RESET)

    def test_reference_assets_are_local_and_no_external_policy_is_required(self):
        for row in load_registry().values():
            for asset in row['required_assets']:
                self.assertTrue((ROOT/asset).exists())

    def test_success_requires_completed_sequence_and_output_evidence(self):
        sm=MachineLoadingStateMachine()
        sequence=list(S)[1:-1]
        for state in sequence[:-1]:
            evidence={'completed_state':state}
            if state in (S.LIFT_RAW_PART,S.REMOVE_FINISHED_PART):evidence['attached']=True
            if state==S.MACHINE_PROCESSING:evidence['part_in_machine']=True
            sm.step(evidence)
        with self.assertRaisesRegex(ValueError,'Completion requires'):
            sm.step({'completed_state':S.SUCCESS})
        sm.step({'completed_state':S.SUCCESS,'part_in_finished_bin':True,'attached':False})
        self.assertTrue(sm.is_success())

    def test_load_only_finishes_after_one_grasp_and_settled_machine_part(self):
        sm=MachineLoadingStateMachine(load_only=True)
        self.assertIn('once', sm.language_instruction)
        for state in sm.sequence[1:-1]:
            evidence={'completed_state':state}
            if state==S.LIFT_RAW_PART:evidence['attached']=True
            if state==S.MACHINE_PROCESSING:evidence['part_in_machine']=True
            sm.step(evidence)
        with self.assertRaisesRegex(ValueError,'machine'):
            sm.step({'completed_state':S.SUCCESS,'attached':False})
        sm.step({'completed_state':S.SUCCESS,'part_in_machine':True,'attached':False})
        self.assertTrue(sm.is_success())
        self.assertEqual(sm.get_target_pose(),sm.stations['machine'])
