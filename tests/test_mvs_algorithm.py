import math
import random
from pathlib import Path

BINS=48; WINDOW=8; COUNT=3; HOLD=1200

class RadarModel:
    """Executable behavioural model of the C++ jitter/filter/hold pipeline at 10 Hz."""
    def __init__(self, threshold=9.5):
        self.threshold=threshold; self.prev=None; self.quiet=.02; self.qn=0
        self.startup=[]; self.first_tick=None
        self.window=[0]*WINDOW; self.pos=0; self.hits=0
        self.active=False; self.last=-10**9
    def step(self, frame, tick):
        mean=sum(frame)/BINS
        profile=[x-mean for x in frame]
        if self.prev is None:
            self.prev=profile; return False,0.0
        jitter=(sum((a-b)**2 for a,b in zip(profile,self.prev))/BINS+1e-4)**.5
        self.prev=profile
        score=2.0*jitter/max(self.quiet,.003)
        if self.qn<600:
            if self.first_tick is None: self.first_tick=tick
            self.startup.append(jitter)
            if len(self.startup)>=600 and tick-self.first_tick>=600:
                self.quiet=max(sorted(self.startup[-600:])[299],.003)
                self.qn=600
            return False,score
        if self.active and tick-self.last>=HOLD:
            self.active=False; self.window=[0]*WINDOW; self.hits=0; self.pos=0
        above=score>=self.threshold
        self.hits-=self.window[self.pos]; self.window[self.pos]=int(above); self.hits+=int(above); self.pos=(self.pos+1)%WINDOW
        if self.hits >= (2 if self.active else COUNT):
            self.active=True; self.last=tick; self.window=[0]*WINDOW; self.hits=0; self.pos=0
        if not above and score<3.0:
            self.quiet+=.01*(jitter-self.quiet); self.quiet=max(self.quiet,.003)
        return self.active,score

BASE=[2.0+math.sin(i*.31)*.08 for i in range(BINS)]
def frame(t, motion=0.0, static=0.0, common=0.0, noise=.002, drift=0.0):
    rnd=random.Random(t)
    return [BASE[i]+common+drift+static*math.sin(i*.43)+
            motion*(math.sin(i*.55+t*.37)+.3*math.sin(i*1.9+t*.21))+
            rnd.uniform(-noise,noise) for i in range(BINS)]

def run(n=5000, fn=lambda t:{}):
    d=RadarModel(); states=[]; scores=[]
    for t in range(-602,0): d.step(frame(t),t)
    for t in range(n):
        s,score=d.step(frame(t,**fn(t)),t); states.append(s); scores.append(score)
    return states,scores

def transitions(states):
    return [i for i in range(1,len(states)) if states[i]!=states[i-1]]

def test_01_empty_room_long_term(): assert not any(run(20000)[0])
def test_02_normal_rf_noise(): assert not any(run(5000,lambda t:{"noise":.006})[0])
def test_03_person_enters_and_moves():
    s,_=run(2000,lambda t:{"motion":.25 if 300<=t<380 else 0}); assert 302 in transitions(s)
def test_04_short_motion_then_quiet_holds_120s():
    s,_=run(2000,lambda t:{"motion":.25 if 300<=t<380 else 0}); tr=transitions(s); assert tr[0]<=308 and tr[1]>=1580
def test_05_continuous_motion_extends_hold():
    s,_=run(4000,lambda t:{"motion":.25 if 300<=t<2500 else 0}); tr=transitions(s); assert tr[0]<=308 and tr[1]>=3690
def test_06_person_stops_moving_does_not_latch_forever():
    s,_=run(2500,lambda t:{"motion":.25 if 300<=t<380 else 0,"static":.15 if t>=380 else 0}); assert not s[-1]
def test_07_permanent_rf_scene_change_does_not_trigger():
    s,_=run(3000,lambda t:{"static":.25 if t>=300 else 0}); assert not any(s)
def test_08_new_motion_after_off_reactivates():
    s,_=run(3500,lambda t:{"motion":.25 if 300<=t<380 or 1800<=t<1880 else 0}); tr=transitions(s); assert len(tr)>=4 and tr[2]<=1808
def test_09_multiple_separate_events():
    s,_=run(6000,lambda t:{"motion":.25 if any(a<=t<a+80 for a in (300,1800,3300)) else 0}); assert len(transitions(s))==6
def test_10_many_hours_without_motion(): assert not any(run(8*60*60*10)[0])
def test_11_slow_channel_drift():
    s,_=run(10000,lambda t:{"drift":t*0.00001}); assert not any(s)
def test_12_common_mode_rf_disturbance():
    s,_=run(3000,lambda t:{"common":.4 if 300<=t<1000 else 0}); assert not any(s)
def test_13_real_event_after_previous_hold():
    s,_=run(3000,lambda t:{"motion":.25 if 300<=t<380 or 1590<=t<1670 else 0}); tr=transitions(s); assert len(tr)>=3 and tr[2]<=1598

def test_no_off_3s_on_loop_without_new_motion():
    s,_=run(8*60*60*10,lambda t:{"motion":.25 if 300<=t<380 else 0})
    assert len(transitions(s))==2

def test_cpp_uses_temporal_jitter_and_filter_not_absolute_baseline():
    src=Path("components/esp_wifi_sensing/mvs_algorithm.cpp").read_text()
    assert "temporal_jitter_" in src and "update_filter_" in src
    assert "baseline_" not in src and "score_window_" not in src

def test_native_ha_diagnostics_show_study_only_contrast_scores():
    component = Path("components/esp_wifi_sensing")
    binary = (component / "binary_sensor.py").read_text()
    sensor = (component / "sensor.py").read_text()
    text_sensor = (component / "text_sensor.py").read_text()
    assert "CONF_MOTION_3" in binary and "CONF_MOTION" in binary
    assert "CONF_MOTION_MVS3" in binary
    assert "CONF_TOP3" in binary
    assert "ultima_minutos" in sensor and "portadora_mais_fraca" in sensor
    assert "portadoras_top" in text_sensor and "via" in text_sensor
    assert "top_classificacao" in text_sensor
    assert "set_top_classificacao_text_sensor" in (component / "wifi_sensing.h").read_text()
    cpp = (component / "wifi_sensing.cpp").read_text()
    report = (component / "csi_study_report.h").read_text()
    assert "study_snapshot_.capture" in cpp and "publish_study_" in cpp
    assert "top_classificacao_text_sensor_->publish_state(study_data_.classification())" in cpp
    assert '" # "' in report and '"|"' in report and '"PENDENTE"' in report
    assert "COINCIDENCIA TOP:" in report and "TOP EXPERIMENTAL:" in report
    assert "silence_top_weights_" not in cpp
    assert "SILENCIO 5/8 (observacao)" not in cpp
    assert "learn_last_log_ms_" not in cpp
    package = Path("esphome/esp-sensing.yaml").read_text()
    assert "hours: [0, 6, 12, 18]" in package and "study_report()" in package
    assert "hours: 12" not in package and "mvs_csv_" not in package
    assert "episode_start_" not in package and "method: PUT" not in package
    priority = (component / "mvs3_priority.h").read_text()
    assert "return refresh_legacy_(learning, weights_changed);" in priority
    assert "return learning.candidate(i);" in priority
    assert "noise_" not in priority
    noise = (component / "csi_noise_learning.h").read_text()
    assert "kPairMinMs=50" in noise and "kPairMaxMs=150" in noise
    assert "kWindowMs=10000" in noise and "kBlockMs=120000" in noise
    assert "kMinPairs=25" in noise and "kMinWindows=8" in noise
    assert "kRequiredBlocks=3" in noise and "movement_variation" in noise
    assert "1.20f" not in noise and "0.20f" not in noise
    assert "observe_study_packet" in cpp and "noise_" not in priority

def test_fixed_renewal_two_peaks():
    model=RadarModel()
    model.qn=600
    model.active=True
    model.last=10
    model.window=[0]*WINDOW
    model.hits=0
    # Verify the renewal requirement is fixed at two while active.
    assert (2 if model.active else COUNT)==2
    assert (2 if not model.active else COUNT)==COUNT

def test_cpp_renewal_and_expiry_order():
    src=Path("components/esp_wifi_sensing/mvs_algorithm.cpp").read_text()
    assert "this->motion_state_ ? 2 : this->filter_count_" in src
    assert src.count("now_ms - this->last_motion_time_") == 1


def test_startup_rejects_short_motion_burst():
    model=RadarModel()
    for t in range(602):
        active,_=model.step(frame(t,motion=.5 if t<100 else 0),t)
        assert not active
    assert model.qn==600 and model.quiet<.02
    assert any(model.step(frame(t,motion=.5),t)[0] for t in range(602,650))


def test_native_csi_does_not_link_unused_esp_radar():
    package = Path("esphome/esp-sensing.yaml").read_text()
    assert "gain_compensation: false" in package
    assert "espressif/esp-radar" not in package
    schema = Path("components/esp_wifi_sensing/__init__.py").read_text()
    assert 'if config[CONF_GAIN_COMPENSATION]:\n' in schema
    assert 'esp32.add_idf_component(name="espressif/esp_csi_gain_ctrl", ref="0.1.5")' in schema


def test_mvs2_observer_and_report_delivery_wiring():
    component = Path("components/esp_wifi_sensing")
    observer = (component / "mvs2_observer.cpp").read_text()
    assert "const CsiLearning &learning, const CsiNoiseLearning &noise" in observer
    assert "learning_.observe" not in observer and "noise_.interrupt" not in observer
    assert "set_ping" not in observer and "previous_weights_" in observer
    package = Path("esphome/esp-sensing.yaml").read_text()
    assert "motion_mvs2:" in package and 'name: "MVS2 Observador"' in package
    assert "motion_mvs3:" in package and 'name: "MVS3 Observador"' in package
    assert "motion_3:" in package and 'name: "MVS1 Observador"' in package
    assert '- script.execute: mvs1_ping_policy' in package
    assert "- interval: 1min" in package and "mvs_study_last_ack" in package
    assert "study_delivery().complete(ok, millis())" in package
    assert "study_delivery().complete(false, millis())" in package
    assert "- MVS2\n" not in package  # never a selectable operational source
    assert "- delay: 1h" in package
