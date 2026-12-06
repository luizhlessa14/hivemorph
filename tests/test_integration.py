"""Native ABI, environmental schema, and end-to-end simulation checks."""
import ctypes
import json
import math
import subprocess
import sys

import pytest

from core.binding import CoreModel
from hive.auth import AuthenticationError, encode_authenticated, verify_authenticated
from hive.consensus import HiveNode, quantize_latent
from hive.protocol import ENVIRONMENT_WIND_SCHEMA, Message, ProtocolError
from hive.wind import WindInbox, encode_wind
from sim.run_integrated import evaluate, simulate


def test_ctypes_core_parity_and_validation(core_library):
    with CoreModel(core_library, learning_rate=0.1, decay=1) as core:
        assert core.update((0,0,0), (0,0,0), (.25,)*4, .01).status == 0
        result = core.update((.01,0,0), (0,0,0), (.25,)*4, .01)
        assert result.status == 1
        assert result.residual == pytest.approx((1,0,0,0), abs=1e-5)
        latent, confidence = core.state()
        assert latent[0] == pytest.approx(.1, abs=1e-6)
        assert math.isfinite(confidence)
        before = core.state()
        for gyro, accel, motor, dt in [((float('nan'),0,0),(0,0,0),(.25,)*4,.01),
                                       ((0,0,0),(0,0,0),(1.01,0,0,0),.01),
                                       ((0,0,0),(0,0,0),(.25,)*4,0),
                                       ((0,0,0),(0,0,0),(.25,)*4,1.1)]:
            assert core.update(gyro,accel,motor,dt).status == -1
            assert core.state() == before
        with pytest.raises(ValueError):
            core.update((0,0),(0,0,0),(.25,)*4,.01)
        core.reset()
        assert core.state()[0] == (0.,)*8
    with pytest.raises(RuntimeError):
        core.state()
    with pytest.raises(ValueError):
        CoreModel(core_library, learning_rate=float('nan'))


def test_c_abi_rejects_bad_counts_and_null_pointers(core_library):
    lib = ctypes.CDLL(str(core_library))
    floatp = ctypes.POINTER(ctypes.c_float)
    lib.hm_create.argtypes = [ctypes.c_float,ctypes.c_float]
    lib.hm_create.restype = ctypes.c_void_p
    lib.hm_destroy.argtypes = [ctypes.c_void_p]
    lib.hm_update.argtypes = [ctypes.c_void_p,floatp,ctypes.c_size_t,floatp,ctypes.c_size_t,
                             floatp,ctypes.c_size_t,ctypes.c_float,floatp,ctypes.c_size_t]
    lib.hm_update.restype = ctypes.c_int
    handle = lib.hm_create(.1,1.)
    try:
        v = (ctypes.c_float*4)(0,0,0,0)
        assert lib.hm_update(handle,v,2,v,3,v,4,.01,v,4) == -2
        assert lib.hm_update(handle,None,3,v,3,v,4,.01,v,4) == -2
        assert lib.hm_update(None,v,3,v,3,v,4,.01,v,4) == -2
    finally:
        lib.hm_destroy(handle)


def test_environment_only_schema_and_authenticated_isolation():
    key = bytes(range(32))
    node = HiveNode('receiver',[0.,0.,0.])
    inbox = WindInbox(node,peer_keys={'peer': key})
    frame = encode_wind('peer',1,[.2,-.1,.4],.8,key=key)
    message, _ = verify_authenticated(frame,keys={'peer':key})
    assert message.schema == ENVIRONMENT_WIND_SCHEMA
    assert len(message.packet.payload) == 3  # No rotor health or native latent fields.
    assert inbox.receive(frame)
    assert not inbox.receive(frame)
    before = node.latent[:]
    local_health = quantize_latent('peer',[.5]*8,.8)
    wrong = encode_authenticated(Message(ENVIRONMENT_WIND_SCHEMA,2,local_health),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(wrong)
    wrong_schema = encode_authenticated(Message(1,2,quantize_latent('peer',[1.,1.,1.],.8)),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(wrong_schema)
    oversized = encode_authenticated(Message(ENVIRONMENT_WIND_SCHEMA,2,quantize_latent('peer',[6.,0.,0.],.8)),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(oversized)
    forged = encode_wind('peer',2,[0.,0.,0.],.8,key=bytes(reversed(key)))
    with pytest.raises(AuthenticationError):
        inbox.receive(forged)
    assert node.latent == before
    assert inbox.receive(encode_wind('peer',2,[0.,0.,0.],.8,key=key))


def test_paired_no_delivery_equals_solo_and_native_receives_telemetry(core_library):
    args = dict(seed=0,library=core_library,agents=3,steps=120,loss=1.0,max_delay=12)
    solo = simulate(**args,use_hive=False)
    hive = simulate(**args,use_hive=True)
    assert solo.wind_rmse_m_s2 == hive.wind_rmse_m_s2
    assert solo.altitude_rmse_m == hive.altitude_rmse_m
    assert solo.final_core_latents == hive.final_core_latents
    assert hive.messages_sent == hive.messages_lost > 0
    assert hive.messages_accepted == hive.messages_delivered == 0
    assert hive.core_updates == 3*119 and hive.core_invalid == 0
    assert any(any(value != 0 for value in latent) for latent in hive.final_core_latents)


def test_reordering_and_loss_counters(core_library):
    opts = dict(seed=2,library=core_library,agents=4,steps=160,loss=.2,max_delay=12,send_interval=5)
    a = simulate(**opts,use_hive=True)
    assert a == simulate(**opts,use_hive=True)
    assert a.messages_sent == a.messages_lost + a.messages_delivered + a.messages_in_flight
    assert a.messages_delivered == a.messages_accepted + a.messages_stale
    assert a.messages_lost > 0 and a.messages_stale > 0 and a.messages_accepted > 0
    no_delay = simulate(**(opts | {'max_delay':0}),use_hive=True)
    assert no_delay.messages_stale == 0


def test_pipeline_benchmark_and_cli(core_library):
    options = dict(seeds=[0,1],library=core_library,agents=2,steps=120)
    report = evaluate(**options)
    assert report == evaluate(**options)
    assert len(report['runs']) == 2
    result = subprocess.run([sys.executable,'-m','sim.run_integrated','--library',str(core_library),
                             '--seeds','1','--agents','2','--steps','120'],capture_output=True,text=True,check=True)
    assert json.loads(result.stdout)['runs'][0]['hive']['core_updates'] == 238
    with pytest.raises(ValueError):
        simulate(seed=0,use_hive=True,library=core_library,steps=109)


def test_core_time_step_boundaries_and_local_extremes(core_library):
    with CoreModel(core_library) as model:
        assert model.update((0,0,0), (0,0,0), (0,0,0,0), 0.0001).status == 0
        assert model.update((0,0,0), (0,0,0), (0,0,0,0), 1.0).status == 1
        before = model.state()
        for dt in (0.00009, 1.0001, float('nan')):
            assert model.update((0,0,0), (0,0,0), (0,0,0,0), dt).status == -1
            assert model.state() == before
        assert model.update((1e38,0,0), (0,0,1e38), (1,1,1,1), 0.01).status == 1
        latent, confidence = model.state()
        assert all(math.isfinite(x) and abs(x) <= (2 if i < 4 else .5) for i,x in enumerate(latent))
        assert math.isfinite(confidence)
