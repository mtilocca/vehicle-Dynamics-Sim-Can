# Literature notes (verified base, 2026-11-10)

Method: bibliographic metadata was taken from pages I opened by HTTP (Crossref API, OpenAlex API, arXiv API, PMLR, SAE Mobilus, KITopen, Mendeley Data, Europe PMC, Zenodo API, GitHub API, PyPI, vendor pages). Search engines were used only to find candidates. Statements about content are limited to abstracts/pages I read; "abstract only" is marked. `refs.bib` holds 78 entries: 55 papers/books and 23 web/dataset/software pages, each with a `note` giving the verification URL. Entries have a `keywords` field T1..T9 (T9 = battery models, extra topic).

Counts of verified entries per assigned topic (papers/books + web pages):
1 vehicle dynamics 10 + 1; 2 simulators/HIL 14 + 11; 3 heavy-duty/mining 8 + 2; 4 timing 7 + 2; 5 SIL-HIL/MBD 5 + 0; 6 CAN 3 + 2; 7 sustainability/education 4 + 0; 8 datasets 2 + 5; battery 2 + 0.

## Topic 1: Vehicle dynamics fundamentals

Kong et al. compare kinematic and dynamic vehicle models for control and report, from experiments, that forecast-error statistics motivate a kinematic-bicycle MPC that also works at low speed where tyre models become singular (abstract only) [kong2015kinematic]. Polack et al. study the kinematic bicycle model against a 9-DOF model and propose a consistency criterion for when it is valid for planning (abstract only) [polack2017kinematic]; Altche et al. propose a simple dynamic model for near-limit planning (title/abstract metadata only) [altche2017simple]. The Dugoff-Fancher-Segel paper (SAE 700377, 1970) is the original source of the tyre force model: tyre forces as functions of normal load, sideslip, inclination and longitudinal slip with wheel rotation as a degree of freedom, qualitatively matched to experiment (page abstract) [dugoff1970analysis]. Pacejka's Magic Formula appears in [bakker1987tyre, pacejka1997magic]; textbook references are [rajamani2012vehicle, gillespie1992fundamentals, pacejka2012tyre] (metadata only, I did not read book content). Villano et al. use a *modified* Dugoff tyre model inside a UKF sideslip estimator and describe it as simple yet comparably accurate to a well-known reference model (abstract only; truncated) [villano2021cross]. Falcone et al. is an MPC steering/braking reference for the controller side [falcone2008mpc].

## Topic 2: Simulators and HIL

Open autonomy simulators found: CARLA (urban driving, sensors) [dosovitskiy2017carla, carlarepo2026], LGSVL/SVL (hooks to Autoware/Apollo; development suspended 2022) [rong2020lgsvl, lgsvlrepo2026], AirSim (physics at high frequency for real-time HITL with MavLink, per abstract) [shah2018airsim], CommonRoad (composable benchmarks; vehicle models from kinematic single-track to multi-body in a BSD package) [althoff2017commonroad, crvehiclemodels2026], F1TENTH and Duckietown (low-cost small-scale platforms for research and education) [okelly2020f1tenth, paull2017duckietown]. Commercial suites with documented HIL/RT paths: CarSim/TruckSim, CarMaker, dSPACE ASM, BeamNG.tech [carsim2026, trucksim2026, carmaker2026, dspaceasm2026, beamngtech2026]. Low-cost HIL attempts: Raspberry Pi + Arduino platform at about $215 (abstract) [krauss2016raspberry], a Raspberry Pi + three Arduino UNO power-system HIL (abstract) [fan2024lowcost], Arduino Mega + PC for HEV speed MPC (abstract) [essa2023lowcost], SIL-to-HIL CAT Vehicle testbed [bhadani2018cat], dSPACE-based EV signal-HIL [voduy2016signal]. HIL history and platforms (NI, dSPACE, Typhoon, Simulink Real-Time) are surveyed in [mihalic2022hil]. Chrono's real-time deformable-terrain work targets HIL-class use [serban2023realtime]. See `related_work_table.md`.

## Topic 3: Heavy-duty and mining

Lindgren et al. simulate battery-electric large haul trucks charged from overhead trolley lines on five Aitik-mine drive cycles, with the model verified against measurements from a diesel-electric truck; they conclude BEV operation with an electric road is feasible and much cheaper than diesel-electric under reasonable assumptions (abstract) [lindgren2022drive]. Bao et al. (affiliation not checked) review powertrain options (diesel-electric, trolley assist, battery-only, battery-trolley dynamic/stationary) and fleet productivity (abstracts) [bao2023electrification, bao2024energy, bao2023productivity]. Valenzuela and Valenzuela model trolley assist combined with an electric-mechanical truck model on a Chilean copper-mine route (abstract) [valenzuela2018trolley]; Liu et al. optimise battery-electric haul-truck sizing/gearing with models validated on on-site data (abstract) [liu2024optimal]; Feng et al. model hybrid-electric mining trucks in Simulink with cost-benefit analysis (abstract) [feng2016hybrid]; Wei et al. address ESS sizing for trolley-assisted BEV haul trucks (metadata only, no abstract retrieved) [wei2025optimal]. Western Australia: trade press reports a BHP/Rio Tinto trial of two Cat 793 XE Early Learner battery-electric trucks at Jimblebar (Pilbara), stated as 240-tonne payload, 564 kWh LFP pack, regenerative braking, >100 operating hours and 200 laps [pvmag2026pilbara]; and a pre-feasibility Cosmos (nickel, WA, underground) all-electric fleet study by IGO, Perenti and ABB [gmr2024cosmos]. Both are company-reported trade press, not peer-reviewed. Note the trial trucks are described at 240 t payload; the project's 218 t figure was not checked against any source here.

## Topic 4: Real-time evaluation

DWT cycle-counter use on Cortex-M3/M4/M7 (not M0) via DEMCR.TRCENA and DWT_CTRL.CYCCNTENA, with CYCCNT at 0xE0001004, is documented in a practitioner blog [styger2017dwt] (blog; the ARM TRM page returned HTTP 403). Wilhelm et al. describe WCET bounding as necessary for hard real-time and hard on modern architectures with caches/pipelines (abstract) [wilhelm2008wcet]; measurement alone cannot bound WCET (my inference from that abstract, not a quote). Cervin et al. provide Jitterbug/TrueTime tools to analyse how timing affects control performance (abstract) [cervin2003control]. RTOS comparisons: Ungurean compares RTOS timing on small MCUs (abstract) [ungurean2020timing]; a UL blog benchmark on an STM32F429 with Zephyr 2.6.0 and FreeRTOS 10.4.4 (RTOSBench subset, 1000 runs) reports Zephyr cooperative context switch at 524 cycles vs 223 for FreeRTOS [ul2022rtos]. Linux side: PREEMPT_RT latency on ARM boards with cyclictest (abstract) [adam2021preempt], analytical bounds on PREEMPT_RT scheduling latency versus cyclictest [bristot2020demystifying], survey [reghenzani2019realtime]; probabilistic timing survey [davis2019probabilistic].

## Topic 5: SIL to HIL, single-source, MBD

Keil et al. study moving test cases from HiL benches to SiL (abstract) [keil2024sil]; Szalay proposes X-in-the-Loop validation connecting physical and virtual testing (abstract) [szalay2021xil]; Balan et al. describe SiL/HiL inside a digital-twin V-cycle for headlamp validation (abstract) [balan2025sil]; Tang et al. survey ADS testing [tang2023survey]. FMI is the standard for tool-independent model exchange [blochwitz2011fmi] (title only). The CAT Vehicle testbed explicitly targets an easy transition from simulation to HIL [bhadani2018cat]. dSPACE ASM advertises the same models for HIL, MIL, SIL and cloud [dspaceasm2026]; CarMaker offers MIL/SIL/HIL/VIL [carmaker2026]. These are commercial multi-tool chains; I did not find an open, single-source-code plant that is compiled unchanged for both Linux SIL and an RTOS MCU (see gaps).

## Topic 6: CAN, DBC, SocketCAN

SocketCAN implements CAN protocols for Linux through the Berkeley socket API and network interfaces [socketcan2026]. Dickey and Lu study longitudinal control actuation of heavy-duty vehicles over SAE J1939 and note that the measured actuation characteristics matter for vehicle modelling and control design (abstract) [dickey2003j1939]. Buscemi et al. reverse-engineer CAN signal encoding with ML (abstract), and Elmadani et al. decode CAN to ROS (abstract), both showing that CAN signal definitions are often proprietary or unknown [buscemi2020can, elmadani2021can2ros]. cantools is a DBC-capable Python tool per its name/description only (DBC support not confirmed on a page I read) [cantools2026]. CarMaker's extended variant interfaces CAN/CAN-FD via USB adapters [carmaker2026].

## Topic 7: Sustainability, cost, accessibility

Gupta et al. quantify computing's footprint as carbon from operational energy plus hardware manufacturing and infrastructure (abstract, which I saw truncated) [gupta2022chasing]. Pirson and Bol give a bottom-up life-cycle method for embodied carbon of IoT edge devices (title/metadata only; no abstract retrieved) [pirson2021embodied]. Patterson et al. show ML training emissions depend strongly on practices and recommend reporting emissions (abstract) [patterson2022carbon]. For accessibility: Duckietown and F1TENTH explicitly target low cost for education/research [paull2017duckietown, okelly2020f1tenth]; Krauss reports a full control-education platform for about $215 [krauss2016raspberry]; Lotfi et al. promote open-source hardware/software platforms in mechatronics education (title/metadata only) [lotfi2020opensource]. I did not find any source quantifying energy or carbon of HIL rigs or vehicle simulators (see gaps), so the sustainability argument must rest on own measurements (board power, rig cost) plus these general sources.

## Topic 8: Datasets

See `datasets.md`: KIT multi-surface manoeuvres (CC BY-SA 4.0; slip angle and tyre-model parameters; 1 passenger car) [schulz2026kit]; Kontos et al. Mendeley (CC BY 4.0; 17.5 h; steering, ax, ay, yaw rate, wheel speeds) [kontos2024mendeley]; jkk_dataset_03 (naturalistic; licence not stated) [jkk2026dataset03]; DT-CARGO (heavy trucks, 10 Hz GPS speed only; article CC BY, Zenodo record ODbL) [balke2023dtcargo]; NREL/NLR Fleet DNA and vocational drive cycles (1 Hz) [nlr2026fleetdna, duran2018vocational, duran2017vocational].

## Topic 9 (extra): Battery models

Tremblay and Dessaint: easy-to-parameterise battery dynamic model from datasheet points, validated on four battery types (abstract) [tremblay2009battery]. Saldana et al.: review of battery models for EV simulation, equivalent circuits favoured for real-time simulation (abstract) [saldana2019battery].

## Gaps (phrased as "I did not find ... in the sources I searched")

1. I did not find an open-source heavy-duty or mining-truck plant simulator that runs both as Linux SIL and as a hard-timed loop on a microcontroller. The mining simulation papers I read are offline studies [lindgren2022drive, valenzuela2018trolley, feng2016hybrid].
2. I did not find a published open-source HIL plant model using Zephyr (or another RTOS) on an STM32-class MCU with real CAN for vehicles; low-cost HIL papers I found target education, power systems, small robots or HEV speed control.
3. I did not find, on the vendor pages I opened, any price or a statement that CarSim/TruckSim, CarMaker or dSPACE ASM run on microcontroller-class hardware; this supports a cost/accessibility argument only as "not stated", and prices must be sourced separately (not obtained).
4. I did not find an open dataset of measured lateral/yaw dynamics of a heavy-duty or mining haul truck (datasets.md).
5. I did not find a source quantifying the energy use or lifecycle carbon of HIL rigs or vehicle-simulation infrastructure, or a comparison to an MCU-based rig.
6. I did not find a Dugoff-model validation for very heavy vehicles (>100 t) or for off-road/mining surfaces in the sources searched (Dugoff literature found concerns passenger-car estimation [villano2021cross]).
7. I did not find in the sources opened a published timing/jitter characterisation of Zephyr on a Cortex-M7 at 10 ms plant-loop level (the only Zephyr numbers found are a vendor blog on an STM32F429 [ul2022rtos]).

## Positioning notes

- Closest competitors to the claim: commercial HIL-capable suites with truck/mining content (TruckSim, dSPACE ASM with a mining truck offering, CarMaker commercial-vehicle content) for the capability; AirSim and the CAT Vehicle testbed for "open simulator with real-time HITL / easy SIL-to-HIL"; Krauss / Fan / Essa for low-cost HIL on commodity microcontrollers. None of the abstracts or pages I read combined all of: open, mining-class, MCU hard-timed, real CAN.
- Do not claim validation: the README says the model is verified, not validated. The KIT and Kontos datasets are the realistic route to a passenger-car-scale validation of the structure; heavy-duty parameter validation has no open data found.
- Dugoff is cited from the original SAE paper; combined-slip behaviour is a known simplification (my statement; the sources read here do not benchmark it against Pacejka).

## UNVERIFIED (not in refs.bib; do not cite without verifying)

- Apollo platform paper; BeamNG academic papers (only vendor page verified); AirSim venue details beyond Crossref metadata.
- CAN specification (Bosch 1991), CAN FD paper by Hartwich (seen only as an OpenAlex row without DOI), SAE J1939 standard documents, Di Natale CAN book (search returned nothing relevant).
- Falcone et al. IEEE TCST 2007 and Borrelli et al. 2005 MPC steering papers (named inside the Falcone 2008 abstract but not opened as records).
- ARM Cortex-M7 TRM / ARMv7-M ARM text on DWT_CYCCNT (HTTP 403); DWT facts rest on a blog.
- Other RTOS benchmark claims seen only in search-result summaries (VAIOS blog numbers, "2026 RTOS Performance Report" Design News claim of 45% faster Zephyr scheduler): not opened, not used.
- Islami et al. 2025 (RSER, decarbonisation of lithium/nickel/cobalt supply chains): abstract opened but no Western-Australia haulage content confirmed, so not included. Pryalukhin 2025 (WEVJ electric dump truck), Canullan and Anani 2026 (SSRN LCA of autonomous BEV haul trucks, preprint) and Alipour and Dia 2026 (SSRN): seen as search rows only, not read.
- Cat 793 / 218 t vehicle data sheet; any OEM figures for the target truck (not looked up).
- TIB "Vehicle Dynamics Dataset", commaSteeringControl, OpenLKA, Open ACC Database: seen only as names in search summaries.
- Davis and Cucu (probabilistic timing survey): second author spelling and article number taken from OpenAlex/DOI only; DROPS page not opened.
- NREL Fleet DNA licence/terms and Fleet DNA raw-data availability: not stated on pages read.

## Blocked / failed

- nrel.gov did not resolve from this machine (DNS); worked around via nlr.gov (NREL's new name per the page footer). WebFetch to ScienceDirect returned 403; DT-CARGO details were read via Europe PMC instead. IEEE Xplore, ACM and Elsevier landing pages were not opened (publisher bot protection or no need); their metadata came from Crossref/OpenAlex. A Crossref lookup for the DROPS DOIs failed (DataCite-registered), so those were taken from the DROPS page / OpenAlex. No sandbox blockage prevented verification of any entry kept in refs.bib.
