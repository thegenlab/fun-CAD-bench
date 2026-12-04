"""Short interface probes only; these do not establish functional success."""
import importlib.util
import json
import hashlib
from pathlib import Path
import binding
from benchmark_templates.native import run, Operation

root = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('assigned_template', root.parent/'template/W07.py')
template_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(template_module)
template = template_module.build(binding.PROTOCOL)
template.validate()
assert binding.PROTOCOL == json.loads((root.parents[2]/'design/template_adjustment.json').read_text())['parameters']
results = []
for name, operations in [
    ('wind', [Operation('handle',0,0.002,'position',binding.PROTOCOL['handle_turn_rad'],1.5,1.2,0.5)]),
    ('reverse', [Operation('drum_reverse',0,0.002,'effort',-0.5,0.5)]),
    ('release', [Operation('release',0,0.002,'position',0.3,2.5,30,0.1),Operation('handle',0,0.002,'position',0,1.5,1.2,0.5)]),
    ('reengage', [Operation('release',0,0.002,'position',0,2.5,30,0.1),Operation('drum_reverse',0,0.002,'effort',-0.5,0.5)])]:
    model = binding.build_model(None,0.0005,binding.PROTOCOL)
    assert set(model.objects['bodies']) == {'frame','drum','input','pawl','benchmark_payload'}
    for action in template.trials[0].actions:
        assert action.port in model.actuators
    for check in template.trials[0].checks:
        import re
        for signal in re.findall(r"signal\('([^']+)'\)",check.expression):
            assert signal in model.signals
    assert model.before_step and model.after_step and model.commit_inputs
    result = run(model,operations,duration_s=0.002,step_s=0.0005,output=root/'probes'/name)
    results.append({'probe':name,'status':result['status'],'steps':result['steps'],'error':result['error']})
    assert result['status'] == 'completed'
prepared=json.loads((root.parent/'prepared/prepared.json').read_text())
files=[]
for body in prepared['bodies']:
    path=Path(body['source_file'])
    digest=hashlib.sha256(path.read_bytes()).hexdigest()
    assert digest == body['source_sha256']
    files.append({'file':str(path),'sha256':digest,'bytes':path.stat().st_size,'prepared_solid_count':len(body['source_solid_ids'])})
assembly=root.parents[2]/'design/winch_assembly.step'
content=assembly.read_text()
assert content.startswith('ISO-10303-21;') and 'END-ISO-10303-21;' in content
files.append({'file':str(assembly),'bytes':assembly.stat().st_size,'sha256':hashlib.sha256(assembly.read_bytes()).hexdigest(),'manifold_solid_brep_records':content.count('MANIFOLD_SOLID_BREP(')})
(root/'verification.json').write_text(json.dumps({'protocol_matches_constructor':True,'probes':results,'source_exports':files,'scope':'Short native interface probes and exported-file integrity inspection; no full functional or CAD certification.'},indent=2)+'\n')
