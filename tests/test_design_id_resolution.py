import unittest
from unittest.mock import patch
from scenarios.launcher import dispatch


class DesignResolutionTest(unittest.TestCase):
    def test_legacy_cli_is_not_intercepted(self):
        self.assertFalse(dispatch(['--task','Isaac-Move-Cylinder-G129-Dex1-Wholebody']))

    def test_conflicting_task_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'either --task or --design-id'):
            dispatch(['--design-id','D006','--task','X'])

    def test_new_design_routes_to_existing_script_with_headless_translation(self):
        with patch('scenarios.launcher.os.execv') as execv:
            dispatch(['--design-id','D006','--device','cpu','--no_render'])
        argv=execv.call_args.args[1]
        self.assertIn('--headless',argv)
        self.assertIn('D006',argv)
        self.assertNotIn('--no_render',argv)

    def test_legacy_design_uses_original_task_path(self):
        with patch('scenarios.launcher.sys.argv',['sim_main.py']):
            self.assertFalse(dispatch(['--design-id','D001']))
