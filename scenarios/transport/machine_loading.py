"""Observable, guarded sequence for a one-workpiece press-cell demonstration."""
from enum import Enum


class MachineLoadingState(str, Enum):
    RESET = 'RESET'
    APPROACH_RAW_BIN = 'APPROACH_RAW_BIN'
    ALIGN_RAW_BIN = 'ALIGN_RAW_BIN'
    REACH_RAW_PART = 'REACH_RAW_PART'
    GRASP_RAW_PART = 'GRASP_RAW_PART'
    LIFT_RAW_PART = 'LIFT_RAW_PART'
    RETREAT_RAW_BIN = 'RETREAT_RAW_BIN'
    NAVIGATE_TO_MACHINE = 'NAVIGATE_TO_MACHINE'
    ALIGN_MACHINE = 'ALIGN_MACHINE'
    INSERT_WORKPIECE = 'INSERT_WORKPIECE'
    RELEASE_WORKPIECE = 'RELEASE_WORKPIECE'
    RETREAT_MACHINE = 'RETREAT_MACHINE'
    MACHINE_PROCESSING = 'MACHINE_PROCESSING'
    APPROACH_MACHINE = 'APPROACH_MACHINE'
    GRASP_FINISHED_PART = 'GRASP_FINISHED_PART'
    REMOVE_FINISHED_PART = 'REMOVE_FINISHED_PART'
    NAVIGATE_TO_FINISHED_BIN = 'NAVIGATE_TO_FINISHED_BIN'
    PLACE_FINISHED_PART = 'PLACE_FINISHED_PART'
    RETREAT = 'RETREAT'
    SUCCESS = 'SUCCESS'
    FAILURE = 'FAILURE'


_FULL_SEQUENCE = list(MachineLoadingState)[:-1]
_LOAD_ONLY_SEQUENCE = _FULL_SEQUENCE[:_FULL_SEQUENCE.index(MachineLoadingState.MACHINE_PROCESSING) + 1] + [MachineLoadingState.SUCCESS]


class MachineLoadingStateMachine:
    language_instruction = ('Load the raw workpiece into the machine, wait for processing, '
                            'remove the finished part and place it into the output bin.')

    def __init__(self, source_y=.18, machine_y=-1.02, output_y=-2.22, load_only=False):
        self.load_only = load_only
        self.sequence = _LOAD_ONLY_SEQUENCE if load_only else _FULL_SEQUENCE
        if load_only:
            self.language_instruction = 'Pick up the raw workpiece once and load it into the machine.'
        self.stations = {'raw': (.65, source_y, .896),
                         'machine': (.65, machine_y, .896),
                         'finished': (.65, output_y, .896)}
        self.reset()

    def reset(self):
        self.current_state = MachineLoadingState.RESET
        self.history = [self.current_state.value]
        self.failure_reason = ''
        self.processed = False
        return self.current_state

    def step(self, observation):
        """Advance only on an observed, successful physical-stage completion."""
        if observation.get('failure'):
            self.current_state = MachineLoadingState.FAILURE
            self.failure_reason = str(observation['failure'])
        else:
            next_state = observation.get('completed_state')
            if next_state is None:
                return self.current_state
            next_state = MachineLoadingState(next_state)
            if next_state in (MachineLoadingState.FAILURE, MachineLoadingState.RESET):
                raise ValueError('Use fail()/reset() for terminal changes')
            index = self.sequence.index(self.current_state)
            if index + 1 >= len(self.sequence) or next_state != self.sequence[index + 1]:
                raise ValueError(f'Invalid machine transition {self.current_state} -> {next_state}')
            if next_state in (MachineLoadingState.LIFT_RAW_PART,
                              MachineLoadingState.REMOVE_FINISHED_PART) and not observation.get('attached'):
                raise ValueError('Cannot lift/remove without a grasped workpiece')
            if next_state == MachineLoadingState.MACHINE_PROCESSING and not observation.get('part_in_machine'):
                raise ValueError('Cannot process before the part settles in the machine')
            if next_state == MachineLoadingState.MACHINE_PROCESSING:
                self.processed = True
            if next_state == MachineLoadingState.SUCCESS:
                placed = observation.get('part_in_machine') if self.load_only else observation.get('part_in_finished_bin')
                if not (self.processed and placed and not observation.get('attached')):
                    destination = 'machine' if self.load_only else 'output bin'
                    raise ValueError(f'Completion requires a released, processed part in the {destination}')
            self.current_state = next_state
        self.history.append(self.current_state.value)
        return self.current_state

    def fail(self, reason):
        return self.step({'failure': reason})

    def is_success(self):
        return self.current_state == MachineLoadingState.SUCCESS

    def is_failure(self):
        return self.current_state == MachineLoadingState.FAILURE

    def get_target_pose(self):
        state = self.current_state
        if state in (MachineLoadingState.RESET, MachineLoadingState.APPROACH_RAW_BIN,
                     MachineLoadingState.ALIGN_RAW_BIN, MachineLoadingState.REACH_RAW_PART,
                     MachineLoadingState.GRASP_RAW_PART, MachineLoadingState.LIFT_RAW_PART,
                     MachineLoadingState.RETREAT_RAW_BIN):
            return self.stations['raw']
        if state in (MachineLoadingState.INSERT_WORKPIECE, MachineLoadingState.ALIGN_MACHINE,
                     MachineLoadingState.APPROACH_MACHINE, MachineLoadingState.GRASP_FINISHED_PART,
                     MachineLoadingState.NAVIGATE_TO_MACHINE, MachineLoadingState.RETREAT_MACHINE,
                     MachineLoadingState.MACHINE_PROCESSING, MachineLoadingState.RELEASE_WORKPIECE):
            return self.stations['machine']
        if self.load_only:
            return self.stations['machine']
        return self.stations['finished']

    def get_navigation_command(self):
        x, y, _ = self.get_target_pose()
        return (.25, y) if self.current_state.value.startswith(('APPROACH', 'ALIGN')) else (-.25, y)

    def get_manipulation_command(self):
        return {'target_pose': self.get_target_pose(), 'phase': self.current_state.value}
