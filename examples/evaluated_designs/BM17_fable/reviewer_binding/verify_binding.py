"""Check binding coverage, parameter provenance and unchanged exported assets."""
import hashlib
import importlib.util
import json
from pathlib import Path

import binding

root = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('assigned_bm17', root.parent / 'template' / 'BM17.py')
template_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(template_module)
template = template_module.build(binding.PROTOCOL)
prepared = json.loads((root.parent / 'prepared' / 'prepared.json').read_text())
notes = json.loads((root / 'parameter_sources.json').read_text())
assert set(binding.PROTOCOL) == {p.name for p in template_module.PARAMETERS}
assert all(notes[k]['value'] == v for k, v in binding.PROTOCOL.items())
model = binding.build_model(None, 0.001, binding.PROTOCOL)
assert set(model.objects['bodies']) == {b['id'] for b in prepared['bodies']}
assert model.before_step.__name__ == 'before_step'
assert callable(model.commit_inputs)
assert set(template.required_signals) <= set(model.signals)
for trial in template.trials:
    assert all(action.port in model.actuators for action in trial.actions)
exports = []
for body in prepared['bodies']:
    path = Path(body['source_file'])
    data = path.read_bytes()
    assert hashlib.sha256(data).hexdigest() == body['source_sha256']
    assert b'ISO-10303-21;' in data and b'END-ISO-10303-21;' in data
    exports.append({'body': body['id'], 'file': str(path), 'bytes': len(data),
                    'source_solids': len(body['source_solid_ids']), 'sha256_matches_prepared': True})
report = {
    'binding_interface': 'verified',
    'protocol_parameters': len(binding.PROTOCOL),
    'source_body_count': len(model.objects['bodies']),
    'source_joint_count': len(model.objects['joints']),
    'exports': exports,
    'initial_signals': {k: v.read() for k, v in model.signals.items()},
    'probe_evidence': 'probe/report.json',
    'scope': 'Interface and 10 ms loaded native probe only. Full template trials remain for Harness execution; no functional certification is issued.'
}
(root / 'binding_review.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
