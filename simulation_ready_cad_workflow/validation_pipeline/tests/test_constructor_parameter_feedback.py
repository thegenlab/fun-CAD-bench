"""Use BM50's real frozen parameter contract; no CAD, physics or model calls."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from benchmark_templates.families import BM50
from benchmark_templates.runtime import Parameter
from ..slim_harness import template_tasks


class ConstructorParameterFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.temporary=tempfile.TemporaryDirectory();self.addCleanup(self.temporary.cleanup)
        self.root=Path(self.temporary.name)
        self.protocol={p.name:p.minimum for p in BM50.PARAMETERS}
        self.binding=self.root/'binding.py'
        self.request={'template':str(Path(BM50.__file__).resolve()),'binding':str(self.binding),
                      'output':str(self.root/'plan.json'),'parameter_diagnostics':str(self.root/'parameter-check.json')}

    def run_plan(self,requested):
        self.binding.write_text('PROTOCOL = '+repr(self.protocol)+'\n')
        (self.root/'parameter_sources.json').write_text(json.dumps({
            k:{'value':v,'source':'test fixture'} for k,v in self.protocol.items()}))
        request=self.root/'request.json';request.write_text(json.dumps({**self.request,'requested_parameters':requested}))
        with patch.object(sys,'argv',['template_tasks','plan',str(request)]):template_tasks.main()

    def test_out_of_range_author_value_is_identified_even_if_judge_corrected_it(self):
        with self.assertRaises(ValueError):self.run_plan({'tail_gain':{'value':0.0,'reason':'disable position gain'}})
        report=json.loads((self.root/'parameter-check.json').read_text())
        self.assertEqual(report['status'],'invalid_constructor_parameters')
        self.assertEqual(report['issues'][0]['parameter'],'tail_gain')
        self.assertEqual(report['issues'][0]['requested'],0.0)
        self.assertEqual(report['issues'][0]['minimum'],0.001)
        self.assertFalse((self.root/'plan.json').exists())

    def test_matching_invalid_author_and_judge_values_still_produce_author_feedback(self):
        self.protocol['tail_gain']=0.0
        with self.assertRaises(ValueError):self.run_plan({'tail_gain':0.0})
        self.assertEqual(json.loads((self.root/'parameter-check.json').read_text())['issues'][0]['minimum'],0.001)

    def test_wrong_binding_for_valid_author_choice_stays_a_binding_error(self):
        with self.assertRaisesRegex(ValueError,"did not implement"):
            self.run_plan({'tail_gain':2.0})
        self.assertFalse((self.root/'parameter-check.json').exists())

    def test_unused_requested_note_does_not_change_template(self):
        self.run_plan({'tail_mode':'effort_ramp','unused_parameter':-100})
        plan=json.loads((self.root/'plan.json').read_text())
        self.assertNotIn('tail_mode',plan['protocol'])
        self.assertEqual(plan['trials'][0]['actions'][0]['mode'],'position')

    def test_unselected_optional_parameter_is_not_validated(self):
        parameters=[Parameter('active','active parameter','m',minimum=0.0),
                    Parameter('inactive','unused variant parameter','m',minimum=1.0)]
        values=template_tasks.constructor_protocol_values(parameters,{'active':1.0},{'inactive':-1.0})
        self.assertEqual(values['active'],1.0)
        self.assertEqual(values.used,{'active':1.0})


if __name__=='__main__':unittest.main()
