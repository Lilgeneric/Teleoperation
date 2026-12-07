"""DOWN interface failures must occur before SDK sockets/threads or Quest."""
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import nero_readonly as module


def details(up=True,bitrate=1000000,state='ERROR-ACTIVE'):
    return [{'link_type':'can','flags':['UP'] if up else [],
             'linkinfo':{'info_data':{'bittiming':{'bitrate':bitrate},'state':state}}}]


@pytest.mark.parametrize('record,expected',[
    (details(up=False),'DOWN'),(details(bitrate=500000),'bitrate'),(details(state='BUS-OFF'),'BUS-OFF')])
def test_bad_transport_never_creates_an_sdk_arm(monkeypatch,record,expected):
    monkeypatch.setattr(module.subprocess,'check_output',lambda *a,**kw:json.dumps(record))
    monkeypatch.setattr(module.AgxArmFactory,'create_arm',lambda *a,**kw:pytest.fail('must not open sockets/threads'))
    with pytest.raises(RuntimeError,match=expected):module.connect_guarded('can1','v121',True)


def test_down_error_contains_exact_recovery_command(monkeypatch):
    monkeypatch.setattr(module.subprocess,'check_output',lambda *a,**kw:json.dumps(details(up=False)))
    with pytest.raises(RuntimeError) as error:module.validate_transport('can1')
    assert f'sudo bash {module.ROOT}/scripts/configure_can.sh can1' in str(error.value)


def test_healthy_transport_is_accepted_without_opening_devices(monkeypatch):
    record=details()
    monkeypatch.setattr(module.subprocess,'check_output',lambda *a,**kw:json.dumps(record))
    assert module.validate_transport('can1')==record[0]


def test_virtual_backend_skips_socketcan_probe(monkeypatch):
    monkeypatch.setattr(module,'validate_transport',lambda *_:pytest.fail('virtual CAN must not query host netlink'))
    arm,guard=module.connect_guarded('can_preflight_virtual','v121',False,interface='virtual')
    try:assert not guard.sent
    finally:arm.disconnect()
