import pytest

from x25s_gui import protocol as p


def test_telemetry_roundtrip_and_units():
    line = "TLM,12,34567,4,2,1,2181926,841,448,2181926,850,437,565,2,2172545,3"
    t = p.parse_telemetry(line)
    assert t is not None
    assert (t.seq, t.ms, t.stage_name, t.app_name) == (12, 34567, "ARMED", "servo")
    assert t.rpm == pytest.approx(84.1) and t.current == pytest.approx(0.448)
    assert t.target_rpm == pytest.approx(85.0) and t.predicted == pytest.approx(0.437)
    assert t.tau == pytest.approx(0.565) and t.live and not t.faulted and t.drops == 3
    rotor = (2181926 - 2172545) * 360 / 2097152
    assert t.rotor_deg() == pytest.approx(rotor)
    assert t.output_deg(50) == pytest.approx(rotor / 50)


def test_telemetry_flags_and_rejects():
    t = p.parse_telemetry("TLM,1,2,6,0,3,0,0,0,0,0,0,0," + str(1 | (0b101 << 8)) + ",0,0")
    assert t.faulted and t.stage_name == "FAULT" and t.app_name == "admit"
    assert t.app_flags == ["前馈饱和", "位置窗口"]
    assert p.parse_telemetry("TLM,1,2,3") is None
    assert p.parse_telemetry("TLM,a,2,6,0,3,0,0,0,0,0,0,0,0,0,0") is None
    assert p.parse_telemetry("STAT,1,2") is None


def test_ack_keeps_commas_free_message():
    a = p.parse_ack("ACK,s5,ERR,ERR need ARMED in MIT mode with fresh feedback and no test running")
    assert a == p.Ack("s5", False, "ERR need ARMED in MIT mode with fresh feedback and no test running")
    assert p.parse_ack("ACK,1,OK") == p.Ack("1", True, "")
    assert p.parse_ack("ACK,1,MAYBE,x") is None


def test_param_line():
    q = p.parse_param("PARAM,3,lim.ff_a,0.5,0,0.6,0.5,A,0")
    assert q is not None and q.name == "lim.ff_a" and q.maximum == 0.6 and not q.integer
    assert p.parse_param("PARAM,8,lim.test_ms,3000,100,3000,3000,ms,1").format() == "3000"
    assert p.parse_param("PARAM,1,x") is None


def test_key_values():
    kv = p.parse_key_values("STAT,1298,STOPPING,mit,fresh=1,reason=feedback current limit,meas_src=status")
    assert kv.kind == "STAT" and kv.head == ["1298", "STOPPING", "mit"]
    assert kv.values["reason"] == "feedback current limit"
    info = p.parse_key_values("INFO,fw=x25s-host-v1,node=1,osc=20,params=nvs")
    assert info.values["params"] == "nvs"
    assert p.parse_key_values("TLM,1") is None


def test_with_id_guards_estop_byte():
    assert p.with_id("a1", "param list") == "#a1 param list"
    with pytest.raises(ValueError):
        p.with_id("a1", "stop!")
    with pytest.raises(ValueError):
        p.with_id("a-1", "info")
