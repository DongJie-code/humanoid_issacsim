import ast
from pathlib import Path
import unittest
from scenarios.registry import ROOT, load_registry


class TaskRegistrationTest(unittest.TestCase):
    def test_all_new_tasks_have_registration_and_real_cfg(self):
        for design,row in load_registry().items():
            if design=='D001':continue
            package=next(p for p in (ROOT/'tasks/g1_tasks').iterdir()
                         if p.is_dir() and (p/'__init__.py').exists()
                         and row['task_id'] in (p/'__init__.py').read_text())
            tree=ast.parse((package/'__init__.py').read_text())
            self.assertTrue(any(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)
                                and n.func.attr=='register' for n in ast.walk(tree)))
            self.assertTrue((package/'mdp.py').is_file())
