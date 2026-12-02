# Open datasets for validation and duty cycles

All pages below were opened on 2026-11-10 (WebFetch, or HTTP GET of the page / repository API from this machine). "Suitability" is my judgement for validating the project's 3-DOF vehicle + Dugoff tyre model; it is not stated by the dataset authors unless marked.

Project context (from README.md): the model is verified against analytical checks and an independent Python re-implementation but is explicitly NOT yet validated against measured vehicle data. Every dataset below is from a passenger car or an on-road truck; none is a mining haul truck.

## 1. KIT: Multi-Surface Driving Maneuvers (key: schulz2026kit)

- URL opened: https://publikationen.bibliothek.kit.edu/1000192628 (DOI 10.35097/44a91t97pmnha1k9, hosted on RADAR4KIT)
- Authors / year: Tobias Schulz, Fadi Snobar (KIT FAST); published 2026-04-30, recorded 2025-05-20 to 2025-11-13.
- Licence: CC BY-SA 4.0 (share-alike: derived data you publish must carry the same licence).
- Vehicle: one rear-wheel-drive Hyundai IONIQ 5, Michelin CrossClimate 2 tyres at nominal pressure.
- Sensors / logging: Kistler Correvit S-Motion optical sensor, ANavS RTK GNSS, tie-rod strain gauges, OEM CAN signals; dSPACE MicroAutoBox III at 1000 Hz, synchronous.
- Signals named on the page: v (velocity), beta (slip angle), a (acceleration), w (angular velocity), w_fl (front-left wheel speed), delta_stm (effective steering angle for single-track model), F_tr (tie-rod forces), M_eps (EPS motor torque), lat/long.
- Manoeuvres: standstill, parking, slow-driving transitions, manual manoeuvres up to 50 km/h at lateral-dynamics limits. Surfaces: alignment turn plates, concrete, cobblestone, two asphalt variants.
- Size / format: 41 runs, 42 minutes total; MATLAB .mat per run (manoeuvre and surface in file name); a MATLAB script with vehicle, steering and tyre parameters; sensor-frame translation vectors.
- Stated purpose (page): evaluating dynamic single-track, steering and tyre models.
- Suitability for 3-DOF + Dugoff: best match found. Measured slip angle (beta) and a parameter script allow direct comparison of vy/yaw/slip trajectories and a fit of Dugoff cornering stiffness and mu on several surfaces.
- Caveats: dry only; manual driving; one vehicle/tyre set; MATLAB-centric; 2-axle ~passenger car, so gross scale mismatch to a 218 t haul truck (validates the model structure, not the heavy-duty parameter set); only up to 50 km/h; page abstract was truncated so details may be missing; share-alike licence.

## 2. Mendeley: Experimental Sensor Data from Vehicles for Dynamic Vehicle Modeling (key: kontos2024mendeley)

- URL opened: https://data.mendeley.com/datasets/x7n6jnjh36/3 (DOI 10.17632/x7n6jnjh36.3)
- Authors / date: Janos Kontos, Laszlo Bodis, Agnes Vathy-Fogarassy; published 2024-11-18, version 3.
- Licence: CC BY 4.0.
- Content: over 17.5 h at 0.01 s sampling, recorded on the Continental Test Track in Veszprem (Hungary) and in the city; three vehicles (models not named on the page).
- Signals: front-axle steering angle (deg), longitudinal and lateral acceleration (g), yaw rate (deg/s), four wheel speeds (km/h).
- Manoeuvres / driving types: calm, aggressive and city driving; variants with reduced tyre pressure (one tyre at a time) and different passenger loads.
- Format: Apache Parquet.
- Suitability: usable for open-loop replay of steering and wheel speed through the model and comparison of ay and yaw rate; good volume. 
- Caveats: no sideslip or ground-truth velocity channel, no vehicle mass/inertia/geometry on the page, so parameters must be identified; vehicles unnamed; steering is at the front axle, not the steering wheel; the related article is listed as "TBD" (journal Mechanical Systems and Signal Processing) and a search result suggested the Figshare copy points to a different paper, so the associated publication is unclear; passenger cars only.

## 3. jkk_dataset_03 (key: jkk2026dataset03)

- URL opened: https://jkk-research.github.io/dataset/jkk_dataset_03
- Authors/date: not stated on the page. Licence: not stated (page shows only "(c) SZE-JKK").
- Content: naturalistic driving by 17 drivers (IDs 001-023 in the page), VW Golf VII reference platform (ADMA, camera, radar, CAN) and Skoda Octavia test platform (ADMA only), 10 ms sampling, localisation 50 ms.
- Signals: VelocityX, YawRate, AccelerationX/Y (ADMA); SteeringTorque and RoadWheelAngleFront (CAN, reference platform only); lane, radar object, GNSS.
- Manoeuvres: lane keeping, car following, oncoming traffic on a test route; no limit handling.
- Formats: .mat files, xlsx labels, MATLAB scripts (github.com/gfigneczi1/hlb); download via SharePoint links.
- Suitability: low for tyre-model validation (naturalistic, far below the friction limit, so Dugoff saturation is never exercised). Possibly useful for low-g yaw-rate response checks on the reference platform.
- Caveats: licence unknown (do not redistribute or build on it without asking); page typo on AccelerationY description; 2-D motion only; steering channel missing on the test platform.

## 4. DT-CARGO (key: balke2023dtcargo)

- Pages opened: Europe PMC full text of the Data in Brief article (PMC10293978; DOI 10.1016/j.dib.2023.109246) and the Zenodo record API https://zenodo.org/api/records/7599687 (DOI 10.5281/zenodo.7599687).
- Authors/year: Georg Balke, Lennart Adenaw (TU Munich), Data in Brief 48, 2023.
- Content: 54 class N3 heavy trucks of 4 German fleets, 7 months, 1.26 million km; GPS position and speed at 10 Hz; GPS coordinates removed and replaced by track-wise metadata (distance, duration, semantic location class); csv; the Zenodo file is one 5.7 GB zip.
- Licence: the article says CC BY; the Zenodo record API reports "odc-odbl" (ODbL) for the data. They differ, so check the actual data licence before reuse.
- Stated applications (abstract): simulation of electrification of heavy commercial vehicles, logistics modelling, driving-cycle construction.
- Suitability: speed profiles for a heavy-truck duty cycle and energy-per-km studies. NOT suitable for validating lateral dynamics or Dugoff (no yaw rate, acceleration, steering, or positions).
- Caveats: on-road long-haul trucks in Germany, not mining; speed-only.

## 5. NREL / NLR Fleet DNA and related duty-cycle reports (keys: nlr2026fleetdna, duran2018vocational, duran2017vocational)

- Pages opened: https://www.nlr.gov/transportation/fleettest-fleet-dna.html (NREL has been renamed National Laboratory of the Rockies; the nrel.gov host did not resolve from this machine), https://www.osti.gov/biblio/1436396, https://www.osti.gov/biblio/1397153.
- Content (Fleet DNA page): operating data of medium- and heavy-duty fleet vehicles by vocation: delivery vans (94 vans, 974 days), tractors (70, 1,150 days), refuse trucks (39, 387 days), transit buses (19, 472 days), bucket trucks, service vans, school buses; "composite data" download and online summaries; tools named: FleetREDI, DRIVE, T3CO.
- Duran et al. (SAE 2018-01-1199, OSTI 1436396): 1 Hz data, 913 vehicles, 16,250 operating days, 30 fleets, 22 US locations, clustered into three operating groups; report NREL/CP-5400-70996.
- Licence / terms: not stated on the pages I read.
- Suitability: representative on-road drive cycles for energy and range sizing of heavy vehicles; not for dynamics validation.
- Caveats: 1 Hz data, US on-road vocations up to class 8 tractors; no mining or off-road haul cycles seen on the pages I read; the OSTI abstract says the paper discusses known limitations (which I did not read).

## Gaps

- I did not find, in the sources I searched, an open dataset of measured dynamics (yaw rate, lateral acceleration, steering) from a heavy-duty or mining haul truck. The closest heavy-vehicle open data found (DT-CARGO, Fleet DNA) contains speed only.
- Lindgren et al. (lindgren2022drive) used five drive cycles from the Aitik mine for simulation, but I did not check whether those cycles are public.
- Not opened: Dataset repositories beyond the five above (e.g. TIB "Vehicle Dynamics Dataset", commaSteeringControl, OpenLKA were only seen as search-result names and are therefore not assessed).
