# Flight software open-items review - 2 November 2026

Scope: read-only review of candidate flight software at commit `702439e`, its
tests, deployment files and `wiki/software/flight_software.md`. No hardware was operated,
dependencies installed, source fixed, or raw measurements/logs changed.

The STM32 application/target backend, Pi service and integrated navigation exist.
The 13 October `STATUS.md` entries saying firmware/application/integration are
missing predate that implementation. Their historical open lists are not the
current implementation inventory. The implementation report documents a passing
29 October host/cross-build/SITL gate; this review does not reproduce that result.

## Open qualification and deployment work

1. **STM32 article bring-up and timing:** reconcile actual PCB pins/clock/module
   variants with the target implementation; measure interrupt/main-loop latency,
   stack watermark, sensor buses, watchdog, DMA recovery, trigger edges and NTC
   hard cutoff. A linked image does not prove target operation.
   Evidence: `wiki/software/flight_software.md:493`, firmware `README.md`.
2. **Calibration and real site data:** prepare the orthophoto/camera/datum bundle;
   survey IMU axes/biases, camera extrinsics and installed pressure/thermistor
   response; calibrate canopy/descent assumptions. `sitemap.py:7` explicitly
   leaves real orthophoto preparation, distortion calibration and datum survey
   open. `Site.descent_speed_mps` is an assumed 10.5 m/s (`sitemap.py:37`).
3. **Lens model and exposure timing:** measure actual trigger-to-frame latency
   instead of assuming 20 ms. Only five-coefficient Brown-Conrady correction is
   implemented (`code/cansat/rectify.py`); show acceptable residuals for the actual
   lens/ISP crop, or implement a suitable model. These are conditional code work
   and calibration tasks, not a demonstrated failure on real images.
   Evidence: `wiki/software/flight_software.md:225`, `:235`.
4. **Pi target performance and Linux provisioning:** demonstrate sustained 5 Hz
   capture/processing, first-fix latency, memory, thermal behavior, UART integrity
   and SD throughput on Pi Zero 2 W; validate systemd, camera timeout/trigger
   setup, writable data partition and shutdown on the real OS/card. Configuration
   checking deliberately does not open the map/devices (`piapp/__main__.py:27`).
5. **Reset/power-loss recovery:** scope resets of either processor, UART faults,
   sensor failures, interrupted NOR/SD writes and full pad waiting/recovery.
   MCU initialization commands PC2/Pi-enable low (`board/stm32/board.c:148`);
   restoring MCU backup state does not preserve Linux across MCU resets. The
   report explicitly retains this limitation (`wiki/software/flight_software.md:115`).
6. **Replace/qualify article-specific assumptions:** radio TCXO voltage is an
   explicit placeholder; IMU mounting matrices are identity assumptions; the
   low-battery policy and other thresholds require measurement. Confirm RF
   configuration/range, endurance and current-season operational requirements.
   Evidence: `code/firmware/stm32/app/config.h:31`, `:41`, `:51`.
7. **Representative navigation/science validation:** real-site aliases, false
   fixes, reacquisition, T2 covariance coverage and mission performance remain
   unproved by procedural imagery. Absolute wind accuracy depends on canopy
   calibration; synthetic agreement is not a physical measurement.
   Evidence: `wiki/software/flight_software.md:502`, `:510` and its requirements table.

Ground UI, below-80 m visual odometry and optional T4 hazard selection are outside
the selected onboard baseline, rather than accidentally omitted baseline code
(`wiki/software/flight_software.md:35`).

## Evidence and documentation gaps

- The documented `.venv/Scripts/python.exe` does not exist here. `python --version`
  invokes the Microsoft Store alias and reports that Python is not found. The
  prescribed `code/tools/verify_flight.py` gate therefore was not run. No fresh
  test, target-link or hardware pass is claimed.
- The referenced 29 October verification `results.json`, cross-check record and
  `BOTS/PLANS/flight-work/fw-hal-report.md` are absent from this checkout. The
  historical counts are report claims, not locally inspected raw results.
- `code/deploy/pi/README.md:101` still describes 32 shared writer slots. Actual
  `Writer` has separate default bounds of 32 frames and 2048 records/raw chunks
  (`code/piapp/storage.py:45`), matching the newer implementation report.
- A source scan of Python/C/headers/TOML/Markdown under `code/`, excluding build
  and bytecode folders, found no TODO/FIXME/TBD/NotImplementedError matches. This
  is not evidence that the implementation is defect-free.
- GitHub issue search through the connected plugin returned an access/validation
  error for this repository; this review does not establish the live issue count.
- The Windows working copy of `enable-trigger.sh` is CRLF while its Git blob is
  LF (`git ls-files --eol`). Preserve LF when transferring shell scripts to Linux;
  no shell syntax/runtime check was available here.

No flight-software source or deployment file was changed by this review.

## Focused review outcome

Two completed read-only Codex Luna/high reviews covered STM32 firmware and
Pi/navigation/deployment separately. Neither established a specific new source
logic defect in its inspected scope. Both corroborated the qualification,
calibration, reset-power and reproducibility gaps above. The main review checked
the cited source/configuration locations and the deployment queue discrepancy.
This limited static review does not establish that all defects have been found.
