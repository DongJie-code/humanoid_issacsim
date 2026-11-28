import json
from pathlib import Path
import subprocess
import sys
import unittest
from scenarios.registry import ROOT, get_design, load_registry


class DemoRegistryTest(unittest.TestCase):
    def test_all_designs_have_unique_tasks_and_existing_assets(self):
        rows=load_registry()
        self.assertEqual(list(rows),[f'D{i:03}' for i in range(1,7)])
        self.assertEqual(len({r['task_id'] for r in rows.values()}),6)
        for design,row in rows.items():
            for path in row['required_assets']:
                self.assertFalse(Path(path).is_absolute())
                self.assertTrue((ROOT/path).is_file(),(design,path))
        with self.assertRaises(ValueError):get_design('D099')

    def test_cli_list_and_info_do_not_launch_isaac(self):
        # The new sim_main metadata flags describe scene-only D001–D005.
        # The unchanged legacy launcher still owns the original demo registry.
        command=[sys.executable,'-c',
                 'import sys; from scenarios.launcher import prelaunch; prelaunch(sys.argv[1:])']
        listing=subprocess.check_output(command+['--list-designs'],text=True)
        self.assertIn('D006',listing)
        info=json.loads(subprocess.check_output(command+['--design-info','D006'],text=True))
        self.assertEqual(info['task_id'],get_design('D006')['task_id'])
