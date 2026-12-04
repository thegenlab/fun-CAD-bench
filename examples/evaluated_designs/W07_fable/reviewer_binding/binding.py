"""Independent W07 binding; source mechanics and callbacks remain intact."""
from pathlib import Path
import json
import math
from benchmark_templates.cad_native import build_native
from benchmark_templates.native import Signal, Actuator
from benchmark_templates.actuators import PointForceTorquePort
from benchmark_templates.fixtures import add_hanging_cable_load

PROTOCOL = {"load_mode":"gravity_mass","load_tolerance_n":3,"phase_s":1.25,"handle_turn_rad":3.14159,"release_open_rad":0.3,"release_closed_rad":0,"load_n":29.43,"reverse_nm":0.5,"lift_min_m":0.012,"hold_tol_m":0.006,"payout_min_m":0.01,"payout_speed_max_m_s":0.15,"ratio":4,"ratio_tol_rad":0.15,"speed_ratio_tol_rad_s":1.5,"torque_gain_min":2,"torque_gain_max":5,"handle_effort_limit":1.5,"handle_gain":1.2,"handle_damping":0.5,"release_effort_limit":2.5,"release_gain":30,"release_damping":0.1}


def build_model(source_dir, step_s, protocol):
    prepared = Path(__file__).resolve().parent.parent / 'prepared' / 'prepared.json'
    model = build_native(prepared)
    records = model.objects['body_records']
    bodies = model.objects['bodies']
    frame, drum, crank, pawl = (bodies[k] for k in ('frame', 'drum', 'input', 'pawl'))
    joints = model.objects['joints']
    input_axis = joints['input_bearing']['spec']['anchor']
    pivot = joints['pawl_pivot']['spec']['anchor']

    def local(body_id, world):
        return tuple(x-y for x,y in zip(world, records[body_id]['position_m']))

    grip = (input_axis[0], 0.139, input_axis[2]-0.110)
    tail_norm = math.hypot(0.15, 1.0)
    knob = (pivot[0]-0.050*0.15/tail_norm, -0.076, pivot[2]+0.050/tail_norm)
    handle = PointForceTorquePort(crank, frame, point_local=local('input', grip),
        axis_point_reference=local('frame', input_axis), axis=(0,-1,0),
        max_force_n=protocol['handle_effort_limit']/0.110)
    release = PointForceTorquePort(pawl, frame, point_local=local('pawl', knob),
        axis_point_reference=local('frame', pivot), axis=(0,1,0),
        max_force_n=protocol['release_effort_limit']/0.050)
    model.actuators.update(handle=handle, release=release,
        drum_reverse=Actuator(drum, 'body_torque', reference=frame,
                              axis=(0,1,0), react_on_reference=False))
    if protocol['load_mode'] != 'gravity_mass':
        raise ValueError('This reviewed instance uses the requested gravity_mass preparation.')
    fixture = add_hanging_cable_load(model, drum_id='drum', frame_id='frame',
        axis=(0,1,0), radius_m=0.032,
        mass_kg=protocol['load_n']/abs(float(model.system.GetGravitationalAcceleration().z)),
        initial_center=(-0.032,0,-0.25), stiffness_n_m=30000.0, damping_ratio=0.2)
    for prefix, body, axis in [('handle',crank,(0,-1,0)), ('drum',drum,(0,1,0)), ('release',pawl,(0,1,0))]:
        model.signals[prefix+'.angle_rad'] = Signal(body,'body_angle',reference=frame,axis=axis)
        model.signals[prefix+'.speed_rad_s'] = Signal(body,'body_angular_speed',reference=frame,axis=axis)
    scalar = lambda fn: Signal(fn, 'source_scalar')
    model.signals['handle.torque_nm'] = scalar(lambda: handle._last_input)
    model.signals['drum.torque_nm'] = scalar(lambda: fixture.tension_n*fixture.radius_m)
    model.signals['load.force_n'] = scalar(lambda: fixture.tension_n)
    model.signals['load.position_m'] = Signal(fixture.body,'body_position',axis=(0,0,1))
    model.signals['load.speed_m_s'] = Signal(fixture.body,'body_speed',axis=(0,0,1))
    angle = model.signals['drum.angle_rad']
    initial_angle = angle.read()
    model.signals['rope.payout_m'] = scalar(lambda: -fixture.radius_m*(angle.read()-initial_angle))

    # Actual pawl vertices inside the tooth-tip cylinder indicate geometric
    # engagement availability, not contact force or a claim that locking succeeds.
    import numpy as np
    vertices = []
    for line in Path(records['pawl']['mesh_file']).read_text().splitlines():
        if line.startswith('v '):
            vertices.append([float(x) for x in line.split()[1:4]])
    vertices = np.asarray(vertices)
    def nose_clearance():
        q = pawl.GetRot()
        w,x,y,z = float(q.e0),float(q.e1),float(q.e2),float(q.e3)
        rotation = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                             [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                             [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        pos = pawl.GetPos()
        points = vertices @ rotation.T + (float(pos.x),float(pos.y),float(pos.z))
        # Input shaft translation is taken from its current pose, not a target.
        from simulation_ready_cad_workflow.validation_pipeline.mechanism.pychrono_core import load_pychrono_core
        ch = load_pychrono_core()
        center = crank.TransformPointLocalToParent(ch.ChVector3d(*local('input',input_axis)))
        band = points[(points[:,1] >= -0.080) & (points[:,1] <= -0.072)]
        if not len(band):
            return float('1')
        return float(np.min(np.hypot(band[:,0]-center.x,band[:,2]-center.z))-0.022)
    model.signals['pawl.tip_clearance_m'] = scalar(nose_clearance)
    model.signals['pawl.engaged'] = scalar(lambda: float(nose_clearance() <= 0.0))
    model.scope += '; pawl.engaged measures tooth-envelope occupancy; locking is independently tested by load/rope motion; drum torque is actual cable load torque'
    return model
