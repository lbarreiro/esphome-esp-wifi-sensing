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

## Experimental movement/silence report (diagnostic only)

MVS1, MVS3, movement learning, hysteresis, 5/8 qualification (and existing
4/8 retention when needed), TOP selection, threshold, hold and ping policy
remain unchanged. The diagnostic never feeds either detector.

- Original 256-byte CSI, pings ON, same transmitter MAC/channel/layout/PHY
  metadata within each valid pair, 50–150 ms apart. Truncated layouts are
  rejected. No pairs span a pause or the boundary between quiet and movement.
- Both states use the same relative log-amplitude delta per bin, quantized
  in steps of 0.0001, and its 90th percentile. The displayed value is this
  fraction multiplied by 100 (percent of the prior log-amplitude).
- Quiet: both detectors OFF including their holds, and no active raw episode.
  Retain the existing twelve 10-second windows, at least 25 pairs/window
  and eight valid windows per 120-second block. Median of the valid window
  P90s, then median of the last three accepted blocks.
- Movement: collect P90 during the raw-motion phase of the existing
  independently eligible MVS3 episodes, not the 120-second ON hold.
  Require at least five valid pairs, at most 128 per episode. Store the P90
  for the last eight eligible episodes (invalid episodes occupy their slots);
  use the median of at least five measured episodes. An OFF/ON generation
  change or CSI discontinuity invalidates the in-progress movement sample.
- The quiet and movement phases reuse the same 48 x 128 uint16 sample
  buffer. Only the 8 x 48 uint16 movement history and a bounded atomic
  report snapshot are added. No flash writes.
- All strictly 5/8-qualified bins appear in the report. Quality is movement
  divided by max(silence, 0.0001); the denominator floor is one quantization
  step. Rank by descending quality, then absolute motion, then bin index.
  The experimental top can show one candidate but two are required for an
  operational TOP; the study never activates the operational group.
  The old relative silence scale 1.00–1.20 is removed.
- Logs show the report on each normal TOP review (new eligible episode once
  the eight-episode window is full, or guarded weight revision). Previous
  periodic MVS3 diagnostics are removed; essential warnings/errors remain.
- The ESP Sensing package sends the latest coherent study report with its
  snapshot/review date to the CSI ntfy topic at 00:00, 06:00, 12:00 and
  18:00 Europe/Lisbon. The daily event CSV and its RAM buffers are removed;
  use Home Assistant history for detector comparisons.
- Insufficient evidence is PENDENTE, never fabricated zeros. A shared
  measurement metric makes the estimates comparable, but different window
  lengths and self-labelled episodes are limitations. This is not a
  demonstrated improvement in detection; real C6 validation is required.

## Native ESPHome entities for Home Assistant

These optional entities use the same local CSI processing, without MQTT or
additional CSI polling. They are published via the ordinary Home Assistant
ESPHome integration. The operational TOP is available in `portadoras_top`; the experimental TOP is diagnostic only.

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
- `top_classificacao` (text): up to three strictly 5/8-qualified carriers ranked
  by experimental quality, formatted as `bin: movement|silence|quality`
  separated by ` # ` (e.g. `31: 9|0.3|30 # 14: 10|0.5|20`).
  Initially `PENDENTE`; after validation with no qualified carriers,
  `SEM 5/8`. Publish on readiness or changes to membership/order, not
  solely on numeric changes. This is independent of the operational TOP.
- `portadora_mais_fraca` (numeric): the weakest current **candidate** index
  among all 48.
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


### ESP-IDF compatibility

The ESP Sensing package uses native CSI with gain compensation disabled, so
MVS1/MVS3 do not require the esp-radar component or its binary gain-control
library. ESP-IDF 6.1 cannot link the missing 6.1 archive from
espressif/esp_csi_gain_ctrl 0.1.5 when unconditionally installed. Only an
explicit gain_compensation: true requests that optional component; it still
requires a supported IDF version and target. The regular XIAO ESP32-C6
package is validated using ESPHome 2026.12.1.


## MVS2 — observador de contraste (teste A/B)

- MVS1 e MVS3 operacionais mantêm os algoritmos, estado, aprendizagem, 5/8, retenção 4/8, limiar, hold, pings e entidades anteriores. O MVS2 não é uma opção do seletor de movimento nem intervém na aprendizagem de silêncio.
- MVS2 recebe os mesmos pacotes CSI de 256 bytes já analisados pelo parser MVS3, e lê (sem escrever) os pesos e evidência MVS3. Mantém perfil, calibração, filtro, referência de ruído, TOP e hold próprios. Usa a mesma métrica global 70/30, fallback de 48, regras de substituição (+0,05 no ranking e dois episódios) e 2–3 portadoras. Apenas o ranking muda para M/max(S,0,01%) quando há dados; antes disso usa o ranking de movimento original. Não se alteram os gates: uma candidata 0/0 tem qualidade zero, não é artificialmente promovida pela razão.
- O relatório mantém o TOP experimental estrito (5/8) e acrescenta o TOP real MVS2, que pode diferir devido à retenção/histerese. Começar as 72h de comparação depois de surgir QUALIDADE. A entidade HA **MVS2 Observador** regista os estados do observador; a comparação usa o histórico do Home Assistant.
- Relatório ntfy: 00/06/12/18h Europe/Lisbon, verificação por minuto para recuperar disparos perdidos, fila FIFO RAM de até quatro relatórios imutáveis, repetição após pelo menos 5 min de falha HTTP/ligação. Apenas HTTP 2xx confirma; último horário confirmado persistido. Falha de comunicação após aceitação pelo servidor pode gerar duplicado; os relatórios em RAM não sobrevivem a reinício, e indisponibilidade superior à capacidade perde horários que não chegaram a ser capturados. O CSV diário de comparação e a respetiva acumulação em RAM foram removidos; o relatório de estudo mantém-se.
