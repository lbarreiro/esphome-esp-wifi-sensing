# MVS-256 reference and MVS-3 learned detector

Branch: `feature/mvs3-raw-episode-learning`.

## Two independent detection paths

Both detectors use the existing Wi-Fi CSI radio and the same ping session.
No additional ping traffic is created.

1. **MVS1 / MVS-256 reference (`motion`)**: the existing gain-compensation
   pipeline and parser feed a private `MvsAlgorithm` instance with its own
   temporal profile, quiet jitter, confirmation filter, and ON hold. Its
   discontinuity protection is documented in the MVS1 section below.
2. **MVS-3 / MVS-256 learned (`motion_3`)**: a separate `CsiParser` parses
   the original 256-byte CSI packet before optional gain compensation.
   A separate `ExperimentalMvsAlgorithm` instance owns its own observation
   accumulator, temporal profile, filter, quiet calibration, ON hold, and
   `CsiLearning` state. Its weights never flow into MVS1.

The shared configuration setters supply the *same configured parameters* to
both independent detectors. The radio, packet source and callback scheduling are
necessarily shared; algorithm state and decisions are **not** shared.
The C++ regression test processes identical packets through MVS1 both alone
and alongside an adapting MVS-3, comparing every returned score and state.
This is a software isolation check, not a guarantee of zero shared CPU load.

The unused **MVS2 / CSI-128 comparison detector has been removed**: no parser
instance, algorithm instance, state, binary sensor, or 128-byte comparison
processing remains. A passive packet-length counter for 128-byte CSI may still
appear in INFO logs; it is a diagnostic counter, not a detector.

## Startup calibration (MVS1 and MVS3)

Each detector independently requires at least 600 valid temporal differences
and at least 60 seconds from its first valid difference. At 100 ms this is
approximately one minute after CSI becomes available; sparse CSI or a gap
can extend startup. The first frame only seeds the profile. A discontinuity
restarts incomplete calibration but never restarts an already ready detector.

The reference is the lower median of the most recent 600 jitter values,
rather than the arithmetic mean, resisting short movement bursts. Continuous
motion dominating the startup sample can still bias the reference; a quiet
room at boot is recommended. Neither detector confirms movement during
startup; the MVS3 carrier learner and the silence study do not consume startup
data. After readiness the existing detection/learning logic is unchanged.
Older YAML values below 600 are clamped; larger values still require at least
60 seconds. Each detector adds approximately 2.4 KiB of RAM.

## MVS1: proteção contra interrupções CSI

This MVS1-only guard prevents a long CSI pause or a change in parsed
subcarrier count from being interpreted as a movement peak.

- With router pings ON, a discontinuity is detected when the time since the
  previous supported CSI packet exceeds `max(2000 ms, 3 × update_interval)`.
  At 100 ms the gap limit is 2 seconds.
- With pings OFF, MVS1 retains its temporal profile and confirmation history
  across sparse CSI arrivals so it can wake the router pings. A change of
  parsed subcarrier count or active/passive mode still resets the profile.
  No additional CSI formats are accepted. Passive detection depends on
  valid ambient packets and may be slower or more susceptible to RF changes.
  Boot calibration still requires 600 observations and 60 seconds; starting
  with pings ON is recommended.
- On a discontinuity, MVS1 discards the partial observation accumulator,
  previous temporal profile, confirmation-filter history, and cached score.
- The first complete observation after the discontinuity seeds a fresh
  temporal profile. It is not evaluated as movement and is not added to the
  quiet-baseline calibration.
- The MVS1 threshold, confirmation count, and configured ON hold are unchanged.
  MVS3 processing and its learning state are not modified by this guard.

This is separate from MVS3's own CSI discontinuity handling: each detector
resets only its private temporal state.

## MVS-3 learning

* 48 bins, all retained in the weighted jitter calculation; allowed weights
  remain in `[0.70, 2.00]` and begin at `1.00` on boot.
* Long-term quiet baselines are built from completed five-second blocks with
  enough valid raw-quiet observations. Quiet updates alone do not revise
  candidate weights.
* A raw movement episode must be confirmed by MVS-3, meet minimum duration
  and count conditions, and finish with at least two seconds of raw quiet.
* A learning-eligible episode also needs a fresh eight-observation pre-motion
  baseline and separation from previous eligible episodes. Each subcarrier
  must be quiet before that episode, exceed its individualized threshold in
  at least three observations and for at least 25% of its peak observations,
  and reach a mean movement-to-quiet ratio of at least 4x.
* Only **5 or more valid transitions in the last 8 eligible episodes** earn a
  positive candidate. Relative movement strength is weighted heavily; its
  logarithmic contrast term preserves differences from 4x to 256x.
* Candidate revision is allowed only at a completed quiet block, with at
  least three newly accepted episodes, at least six newly accepted quiet
  blocks, and at least five minutes since the prior revision. A new revision
  applies **90% of the gap** to the candidate, with absolute clamping:

  `weight = clamp(weight + 0.90 * (candidate - weight), 0.70, 2.00)`

The initial 8 eligible episodes and the 5/8 rule are unchanged by the 90%
convergence choice. No learning state is persisted across firmware restarts.

After a committed weight update MVS-3 independently reprojects its quiet
reference and clears its filter/previous profile to prevent a synthetic
temporal jump. This does not recalibrate or reset MVS1.

## Dynamic priority of two or three bins (70/30)

The priority decision is **inactive** until at least two bins qualify under
the existing rolling `5/8` verified quiet-to-motion recurrence rule. At the
end of every **new eligible movement episode**, MVS-3 chooses the two highest
**qualified** candidates; a tie favors the lower bin index. Selection no
longer waits for a guarded weight revision: `rev` only updates the learned
weights. Existing members may be retained at 4/8 when alternatives are insufficient;
new members must qualify at 5/8. Below the retention requirement, an invalid
pair is replaced or priority falls back to the weighted 48-bin detector.
A previously disabled priority automatically reactivates as soon as two
qualify, without waiting for a revision. A single qualified bin is not enough.
When a third eligible bin qualifies at 5/8, it joins the 70% group immediately;
the best eligible third bin outside the original pair is used. If that bin
loses qualification, the group returns to two, or picks another qualified
third. The two original selection slots retain their existing hysteresis.
When both currently selected bins **remain qualified**, a replacement pair
must beat the current pair's weakest candidate by at least 0.05 and stay
best-ranked for **two consecutive eligible episodes**, avoiding frequent
switches from small ranking fluctuations. No changes occur during silence
alone. A selection change clears MVS-3's temporal profile and confirmation
filters and recalibrates its own quiet references, without resetting the
existing 120-second ON hold or any MVS1 state.

Once enabled, global MVS-3 decision energy is
`0.70 * weighted_mean(energy[selected2or3]) +
0.30 * weighted_mean(energy[other46or45])`. Each group is separately
normalized by its total learned weight. **The global 70/30 metric is applied
to every scored observation while at least two qualified selected bins
exist**. No simultaneous-response condition is imposed on the global rule.
With two selected bins, 70% goes to the pair and 30% to the other 46;
with three, 70% goes to the trio and 30% to the other 45.
With zero or one qualified bin, the global score uses the ordinary weighted
48-bin mean. The metrics retain separate quiet references, re-seeded on
membership changes to prevent synthetic threshold jumps.

There is one MVS-3 movement score and one confirmation filter. With a qualified
TOP group, the filter evaluates the global 70/30 score; without one, it
evaluates the weighted 48-bin fallback. Both use the existing configured
threshold, filter window, OFF-to-ON confirmation count, ON renewal count and
120-second hold. The two metrics keep separate quiet references because their
energy scales differ. Selection changes and weight revisions reseed the active
reference and temporal profile without changing MVS1 or cancelling an existing
ON hold. Evaluate real empty-room false positives against the unchanged MVS1
reference.

The 70/30 percentages apply to the **two groups' decision energy**, not
to the individual learning coefficients. There are still 48 learned weights
and all 48 bins contribute to the global decision.

## Large topic headers, every 60 seconds

The existing **60-second interval** is preserved. Each line starts directly
with a clear uppercase topic (`ESTADO:`, `TOP 2:`, `MIN/MAX:`,
`APRENDIZAGEM:` or `DIAGNOSTICO:`), without repeated `MVS3` prefixes or
`===` decorations. ESPHome provides the source tag separately; the firmware
does **not** control the font size in the ESPHome log viewer.

1. `ESTADO:`: currently published movement ON/OFF; whether a
   **qualified TOP group is available**;
   how many seconds since the last actual confirmation; that confirmation's
   route (`GLOBAL48`, `GLOBAL70`, or `SEM`);
   and `70_USADO=A/B (P%)`, the **A observations in the last minute**
   that actually applied 70/30 out of B scored observations. When no
   movement has ever been confirmed, the last confirmation says `SEM`.
2. `TOP 2:`: selected bin numbers, each bin's hits out of 8,
   candidate (`cand`) and committed learned weight (`peso`).
   Also the number of 5/8-qualified bins and eligible episode window.
   When no pair is qualified it says `INATIVO (48 PORTADORAS)`.
3. `MIN/MAX:`: best and worst current candidate bins,
   recurrence, candidate, weight, and promotion/quality counts.
   Because hysteresis stabilizes the selected pair, the best candidate
   can differ from a selected Top 2 bin.
4. `APRENDIZAGEM:`: committed weight revision `rev`,
   accepted/eligible/skipped/rejected episodes, accepted quiet blocks,
   and latest prequiet/transition/10x/256x counts.
5. `DIAGNOSTICO:`: current global decision score, retained motion state,
   raw quiet classification, observed energy and limit, sample counts,
   dropped blocks, hold resets and CSI discontinuities.

The event log for a transition to ON or OFF is also labeled `ESTADO` and
includes the last detection route and the existing 120-second hold. A global
confirmation is labeled `GLOBAL70` if 70/30 was applied to the confirming
observation, or `GLOBAL48` when the 48-bin fallback was used. This is the
**last** confirmed route, not a guarantee that the current observation is
still above the movement threshold.

Individual Top 2 hits are from the last eight eligible episodes;
`cand` can differ from `peso` because the latter changes only at `rev`.
The number of qualified bins counts bins meeting the 5/8 rule, not
eligible episodes. The independent CSI packet-length diagnostic is unchanged.

With the unrestricted global 70/30 weighting, `70_USADO` now reports
how many scored observations happened while a qualified 2-3-bin group existed.
It will typically approach 100% during uninterrupted 2-3-bin qualification,
**not** indicate motion accuracy. Every MVS3 movement confirmation now uses
the same filtered global score: 70/30 with a qualified TOP group, or all 48
bins while that group is inactive.

## Silence classification as a diagnostic

Silence is a separate observation-only study. It never changes learned movement
weights, TOP membership, or the GLOBAL48/GLOBAL70 detection decision. New TOP
members require 5/8; previously selected members may be retained at 4/8 as
implemented in mvs3_priority.h. The silence ranking itself requires 5/8.

- Only original 256-byte CSI, with pings ON and both detectors OFF (including
  their 120-second holds), is considered.
- Pairs must have the same transmitter MAC, primary channel, parsed layout
  (count and first-word-invalid flag), and on ESP32-C6 the same reception PHY
  format, secondary channel and CSI estimate length. Truncated layouts are
  rejected. The elapsed time must be 50–150 ms; no pair spans a window or block.
- Each block lasts 120 seconds and contains twelve 10-second windows. At least
  25 valid pairs are required per window; at least eight valid windows per block.
- For each bin, a window uses the 90th percentile of relative log-amplitude
  variation; a block uses the median of its valid windows. The median of the
  latest three accepted blocks yields the diagnostic variation.
- Three accepted blocks are needed to validate. They need not be consecutive.
  Movement or disabling pings discards the in-progress block, not accepted
  blocks. A ping transition generation prevents OFF/ON with no CSI callbacks
  from joining two sessions. No state is written to flash.
- Only movement-qualified bins (at least 5/8, candidate > 1.0001) are ranked by
  measured variation, lowest first. Ties use lower index. The displayed three
  are the quietest of these candidates. Their diagnostic weights span 1.20 to
  1.00 across all eligible candidates (one candidate receives 1.20). They are
  not used by the detector.
- Logs show SILENCIO PENDENTE (blocks, windows, pairs, interruptions) until
  validation, then SILENCIO 5/8 with per-bin rating, weight and variation.

The study measures comparable observed packets, not proof of an empty room or
a complete RF-format guarantee. Real ESP32-C6 tests remain necessary.

## Native ESPHome entities for Home Assistant

These optional entities use the same local CSI processing, without MQTT or
additional CSI polling. They are published via the ordinary Home Assistant
ESPHome integration. The legacy
minute log still says `TOP 2` and prints the first two selected carriers.
The third selected carrier is available in the new `portadoras_top` entity.

- `top3` (binary sensor): ON when **2 or 3** qualified carriers activate the
  global 70/30 group, OFF below 2. The name TOP3 means the new rule, not
  necessarily three carriers currently selected.
- `ultima_minutos` (numeric): elapsed **whole minutes** since the last
  actual MVS3 movement confirmation. Unknown until the first confirmation
  since boot; updates at least once per minute and immediately on a change.
- `via` (text): route of the **last** movement confirmation:
  `GLOBAL48`, `GLOBAL70` or `SEM`.
- `portadoras_top` (text): exact selected carrier indexes, e.g. `6,17` or
  `6,17,23`; empty when the priority group is inactive.
- `top_classificacao` (text): up to three movement-qualified carriers ranked by
  measured silence, formatted as `bin:movement_rating/silence_weight`, separated
  by `##` (e.g. `12:3/1.20##17:4/1.10`). Movement rating is candidate minus one,
  clipped to 0..1, multiplied by five and rounded. Initially `PENDENTE`; after
  validation with no qualified carriers, `SEM 5/8`. The entity publishes on
  initial state, first validation or changes to its own carrier membership,
  not weight/rating changes or reordering alone. It does not depend on the
  movement TOP composition changing. Logs retain current diagnostic values.
- `portadora_mais_fraca` (numeric): the weakest current **candidate** index
  among all 48, identical to `MIN/MAX: PIOR=#...` in the existing log.
  Unknown until first CSI observation after boot.

For an existing `esp_wifi_sensing: {id: wifi_sensing}`, **add** `top3`
inside the existing ESP Wi-Fi Sensing `binary_sensor:` entry; append
entries to existing `sensor:` and `text_sensor:` blocks (do not create
duplicate top-level YAML keys):

```yaml
binary_sensor:
  - platform: esp_wifi_sensing
    esp_wifi_sensing_id: wifi_sensing
    motion:
      name: CSI Motion 256 Reference
    motion_3:
      name: CSI Motion 256 Learned
    top3:
      name: MVS3 TOP3
      entity_category: diagnostic

sensor:
  - platform: esp_wifi_sensing
    esp_wifi_sensing_id: wifi_sensing
    ultima_minutos:
      name: MVS3 Ultima confirmacao
      entity_category: diagnostic
    portadora_mais_fraca:
      name: MVS3 Portadora mais fraca
      entity_category: diagnostic

text_sensor:
  - platform: esp_wifi_sensing
    esp_wifi_sensing_id: wifi_sensing
    via:
      name: MVS3 Via
      entity_category: diagnostic
    portadoras_top:
      name: MVS3 Portadoras Top
      entity_category: diagnostic
    top_classificacao:
      name: MVS3 TOP Classificacao
      entity_category: diagnostic
```

## Update YAML

In your own ESPHome YAML, keep the independent `motion` and `motion_3`
binary sensors, but **delete the entire `motion_128:` block**, otherwise
ESPHome configuration validation will reject the obsolete key:

```yaml
binary_sensor:
  - platform: esp_wifi_sensing
    esp_wifi_sensing_id: wifi_sensing
    motion:
      name: CSI Motion 256 Reference
    motion_3:
      name: CSI Motion 256 Learned
```

The existing example filename `examples/mvs_three_branches.yaml` is kept
unchanged so automated build paths continue working; its contents now describe
only the two supported detectors.

The external component branch remains:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/lbarreiro/esphome-esp-wifi-sensing.git
      ref: feature/mvs3-raw-episode-learning
    components: [esp_wifi_sensing]
    refresh: 0s
```

## Validation

GitHub Actions runs the Python reference regression suite, host C++ tests,
ESPHome YAML validation, and a full ESP-IDF firmware build.
The C++ tests verify 90% convergence, bounded weights, quiet-only stability,
recurrent transitions, 2-3-bin qualification, single-bin noise rejection,
same-observation joint confirmation, fallback to the calibrated 48-bin
metric, automatic replacement/reactivation after eligible episodes without
a weight revision, and the independence of MVS1 from MVS-3 learning.

Build success is not proof of higher real-world detection accuracy. Compare
the ON/OFF traces of the two sensors against known movement/empty-room periods.
