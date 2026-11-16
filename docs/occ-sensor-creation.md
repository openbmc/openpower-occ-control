# OCC D-Bus Sensor Creation and Population

## Overview

OCC (On-Chip Controller) sensors are exposed on D-Bus under the root path
`/xyz/openbmc_project/sensors` (defined as `OCC_SENSORS_ROOT` in `meson.build`).
The sensors are created **lazily**: a D-Bus object is only instantiated the
first time a value is written to a given path. On every subsequent poll cycle
the existing object is simply updated with a new value.

There are two independent code paths for populating sensors depending on the
interface mode in use at runtime:

| Mode                           | Handler                | Data source               |
| ------------------------------ | ---------------------- | ------------------------- |
| Kernel interface               | `OccPollKernelHandler` | hwmon sysfs files         |
| Application (direct) interface | `OccPollAppHandler`    | OCC POLL command response |

---

## Architecture

```text
OccManager / timer
      │
      ▼
  OccStatus::poll()
      │
      ├─► OccPollKernelHandler::HandlePollAction()   (kernel mode)
      │         ├─ pushTempSensorsToDbus()
      │         ├─ pushExtnSensorsToDbus()
      │         └─ pushPowrSensorsToDbus()  (master OCC only)
      │
      └─► OccPollAppHandler::HandlePollAction()      (app mode)
                ├─ PushTempSensorsToDbus()
                ├─ PushFreqSensorsToDbus()
                ├─ PushPowrSensorsToDbus()
                ├─ PushCapsSensorsToDbus()
                ├─ PushExtnSensorsToDbus()
                └─ PushExttSensorsToDbus()
                          │
                          ▼
              dbus::OccDBusSensors::getOccDBus()   (singleton)
                  setUnit() / setValue() / setOperationalStatus()
                  setChassisAssociation() / setDvfsTemp() / setPurpose()
                          │
                          ▼
              SensorIntf / OperationalStatusIntf /
              AssociationIntf / PurposeIntf
              registered on sdbusplus bus at path
```

---

## P12 Multi-Chassis Naming Convention

P12 systems are multi-chassis with "taps" (core groups). All sensor paths use
the following convention:

```text
/xyz/openbmc_project/sensors/<type>/chassisX_procY_<descriptor>
```

Where:

- `chassisX` — `chassis` followed by the chassis number of the OCC (1-based;
  chassis 0 is the patch panel and has no OCCs)
- `Y` — OCC instance / processor number within the chassis (0-based)
- `<descriptor>` — sensor-type-specific suffix (see tables below)

Power sensors scoped to a single processor carry the `chassisX_procY_` prefix.
Chassis-wide and system-wide sensors do **not** carry a proc prefix:

| Sensor              | D-Bus path                                                |
| ------------------- | --------------------------------------------------------- |
| Chassis total power | `/xyz/openbmc_project/sensors/power/chassisX_total_power` |
| System total power  | `/xyz/openbmc_project/sensors/power/total_power`          |

The system total power is the sum of all chassis total power sensors. If any
chassis total power is not available (`NaN` because the chassis is not active,
or not yet reported), the system total power is also `NaN`. It is published by
`Manager::updateSystemTotalPower()` after each poll and carries the `TotalPower`
purpose.

---

## Sensor Path Construction

All paths share the root `/xyz/openbmc_project/sensors` and are then broken into
sub-trees by type.

### Temperature sensors

Built by `OccPollHandler::BuildTempDbusPaths()` in `occ_poll_handler.cpp`.

Base: `/xyz/openbmc_project/sensors/temperature/`

The suffix is determined by the `fruType` field and the `SensorID` from the OCC
data:

| fruType                         | SensorID type | Example D-Bus path                                         |
| ------------------------------- | ------------- | ---------------------------------------------------------- |
| `VRMVdd`                        | —             | `.../temperature/chassis1_proc0_vrm_vdd_temp`              |
| `processorIoRing`               | —             | `.../temperature/chassis1_proc0_ioring_temp`               |
| `SID_TYPE_DIMM`                 | DIMM          | `.../temperature/chassis1_proc0_dimm5_dram_temp`           |
| `SID_TYPE_DIMM` (hottest)       | DIMM          | `.../temperature/chassis1_proc0_dimm_dram_temp_hottest`    |
| `SID_TYPE_CORE / processorCore` | Core          | `.../temperature/chassis1_proc0_coregroup3_core0_temp`     |
| `SID_TYPE_CORE / processorCore` | Tap           | `.../temperature/chassis1_proc0_coregroup0_temp`           |
| `SID_TYPE_CORE / processorMMA`  | Core          | `.../temperature/chassis1_proc0_coregroup3_core0_mma_temp` |
| `SID_TYPE_CORE / processorMMA`  | Tap           | `.../temperature/chassis1_proc0_coregroup0_mma_temp`       |

**Variable mapping for core sensors:**

- `coregroupZ` — tap number, 0–7 ; each tap covers 8 cores (tap0=cores 0–7, …
  tap7=cores 56-63)
- `coreW` — core index within the tap, 0–7; uniquely identifies the core inside
  its tap group

The DIMM suffix strings come from the `dimmTempSensorName` map in
`occ_poll_handler.hpp`:

```text
internalMemCtlr → "_intmb_temp"
dimm            → "_dram_temp"
memCtrlAndDimm  → "_dram_extmb_temp"
PMIC            → "_pmic_temp"
memCtlrExSensor → "_extmb_temp"
```

Each core temperature sensor has two associated **threshold** sensors created
once per tap group per FRU type:

| Threshold sensor | Purpose                                                     | Example D-Bus path                                        |
| ---------------- | ----------------------------------------------------------- | --------------------------------------------------------- |
| `dvfs_temp`      | OCC reduces processor frequency above this temperature      | `.../temperature/chassis1_proc0_coregroup3_dvfs_temp`     |
| `tcontrol_temp`  | Fans are increased when current temp exceeds this threshold | `.../temperature/chassis1_proc0_coregroup3_tcontrol_temp` |

The `tcontrol_temp` value is sent by the OCC in the TEMP sensor block at byte
offset 8 of each record (added after `errorTemp`; only present when
`bytesPerSensor >= 9`). The `dvfs_temp` value is at byte offset 6.

`processorIoRing` sensors have only a `dvfs_temp` companion (no
`tcontrol_temp`). VRMVdd and DIMM sensors have neither.

The `occInstance` integer embedded in the path names (e.g. `proc0`, `proc1`)
comes from the OCC instance ID (the chip/processor number) passed into the
handler at construction time. The chassis number (`chassisX`) is also passed to
the handler at construction time.

### Power sensors

Base: `/xyz/openbmc_project/sensors/power/`

The leaf name is looked up from the `powerSensorName` map in
`occ_poll_handler.hpp`, keyed by a **function ID** extracted from the OCC data.
For all proc-scoped sensors the `chassisX_procY_` prefix is prepended at call
time; function ID `system` is the power for the chassis and is published as
`chassisX_total_power`. There is also a system-wide `total_power` that is the
sum of all chassis total power sensors.

| Function ID                              | D-Bus path suffix (after `chassisX_procY_`) |
| ---------------------------------------- | ------------------------------------------- |
| `system` (no proc prefix)                | `chassisX_total_power`                      |
| `1`                                      | `mem_power`                                 |
| `5`                                      | `proc_power`                                |
| `9`                                      | `cache_power`                               |
| `13`                                     | `io_a_power`                                |
| `16`                                     | `fans_a_power`                              |
| `34`                                     | `pcie_power`                                |
| `43`                                     | `avdd_total_power`                          |
| _(full table in `occ_poll_handler.hpp`)_ |                                             |

Chiplet-level extended power sensors use inline path construction:

```text
/xyz/openbmc_project/sensors/power/chassis1_proc0_chiplet_power
/xyz/openbmc_project/sensors/power/chassis1_proc0_chiplet_mem_power
```

### Total power / caps sensor

`PushCapsSensorsToDbus()` publishes the chassis total power:

```text
/xyz/openbmc_project/sensors/power/chassisX_total_power
```

The system-wide sensor is the sum of these:

```text
/xyz/openbmc_project/sensors/power/total_power
```

Only the system-wide sensor receives the `TotalPower` purpose tag via
`setPurpose()`, and it is associated with chassis 0 (the full system).

---

## Lazy D-Bus Object Creation (occ_dbus.cpp)

`OccDBusSensors` is a singleton (`getOccDBus()`). It owns four maps of live
D-Bus interface objects:

| Map                   | Interface               | Created by                                             |
| --------------------- | ----------------------- | ------------------------------------------------------ |
| `sensors`             | `SensorIntf` (Value)    | `setMaxValue` / `setMinValue` / `setValue` / `setUnit` |
| `operationalStatus`   | `OperationalStatusIntf` | `setOperationalStatus`                                 |
| `chassisAssociations` | `AssociationIntf`       | `setChassisAssociation`                                |
| `purposes`            | `PurposeIntf`           | `setPurpose`                                           |
| `dvfsTemps`           | `SensorIntf`            | `setDvfsTemp`                                          |

Each `set*` method checks whether a path already exists in its map. If not, it
constructs the interface object on the spot and registers it on the bus.
Subsequent calls to the same path only update the property value.

```cpp
// Example from setValue():
if (!sensors.contains(path))
{
    sensors.emplace(path,
        std::make_unique<SensorIntf>(utils::getBus(), path.c_str()));
}
sensors.at(path)->value(value);
```

---

## Kernel Interface Path (OccPollKernelHandler)

Data source: hwmon sysfs directory returned by `statusObject.getHwmonPath()`.

### Temperature sensors (`pushTempSensorsToDbus`)

1. Scan hwmon dir for files matching `temp\d+_label`.
2. Read the `label` file → sensor ID (`uint32_t`).
3. Read the companion `fru_type` file → FRU type.
4. Call `BuildTempDbusPaths()` to obtain the D-Bus path.
5. On first occurrence of a DVFS path, read the `max` file and call
   `setDvfsTemp()`.
6. Read the `fault` file; if non-zero, set value to `NaN`.
7. Otherwise read the `input` file for the temperature (in millidegrees).
8. Resolve conflicts (multiple sensors mapping to the same path) — keep highest,
   or `NaN` if one is faulted and the other reads zero.
9. After all files are processed, publish every resolved value via
   `setValue(value * 1e-3)` and `setOperationalStatus()`.
10. On first publish for a path, call `setChassisAssociation()` and record the
    path in `statusObject.existingSensors`.

### Extended sensors (`pushExtnSensorsToDbus`)

1. Scan hwmon dir for files matching `extn\d+_label`.
2. Parse the label string to extract the sensor name as a 32-bit hex ID (last 8
   characters).
3. Only `EXTN_LABEL_PWRP` (processor power) and `EXTN_LABEL_PWRM` (memory power)
   are pushed to D-Bus; all other extended sensor types are ignored.
4. Read the `input` value, extract the last 4 hex characters as `uint16_t`.
5. Apply PS derating factor to convert DC to AC watts.
6. Publish via `setUnit()` / `setValue()` / `setOperationalStatus()`.

### Power sensors (`pushPowrSensorsToDbus`) — master OCC only

1. Scan hwmon dir for files matching `power\d+_label`.
2. Read label string; parse middle field of `<sensorId>_<functionId>_<apss>`
   format via `getPowerLabelFunctionID()`.
3. Look up function ID in `powerSensorName` to obtain path suffix.
4. Prepend `chassisX_procY_` for all proc-scoped sensors; the `system` function
   ID is published as `chassisX_total_power`
5. Read the companion `input` file for the watt value.
6. Publish via `setUnit()` / `setValue()` / `setOperationalStatus()`.
7. The Manager sums all `chassisX_total_power` readings into the system
   `total_power` sensor (`Manager::updateSystemTotalPower()`)

---

## Application Interface Path (OccPollAppHandler)

Data source: the binary response buffer (`PollRspData`) from sending OCC POLL
command `{0x00, 0x00, 0x01, 0x20}` directly to the OCC device.

### Poll response layout

```text
Bytes 0–4   : skipped
Bytes 5–36  : 32-byte fixed header (state, mode, elog info, etc.)
Bytes 37–46 : "SENSOR" tag (6 bytes) + numBlocks (1) + blockVersion (1)
Bytes 47+   : sensor blocks, each prefixed with a 4-byte label tag
```

`HandlePollAction()` iterates over `numBlocks`, matching each 4-byte label tag
to a handler:

| Label tag | Handler                 | D-Bus category                       |
| --------- | ----------------------- | ------------------------------------ |
| `TEMP`    | `PushTempSensorsToDbus` | Temperature (hottest per FRU type)   |
| `FREQ`    | `PushFreqSensorsToDbus` | Frequency (parsed, not yet on D-Bus) |
| `POWR`    | `PushPowrSensorsToDbus` | Power (per function ID)              |
| `CAPS`    | `PushCapsSensorsToDbus` | Total power / cap reading            |
| `EXTN`    | `PushExtnSensorsToDbus` | Chiplet proc/mem power               |
| `EXTT`    | `PushExttSensorsToDbus` | Per-sensor temperatures              |

### TEMP block (`PushTempSensorsToDbus`)

Each record is at least 9 bytes: `SensorID (4)`, `fruType (1)`, `temp (1)`,
`dvfsTemp (1)`, `errorTemp (1)`, `tcontrolTemp (1)`. OCC will only be publishing
one temperature per FRU type in the TEMP block. `tcontrolTemp` is only read when
`bytesPerSensor >= 9`; older 8-byte records leave the tcontrol sensor
unpopulated.

### EXTT block (`PushExttSensorsToDbus`)

Each record is 6 bytes: `SensorID (4)`, `fruType (1)`, `temp (1)`. Unlike the
TEMP block, each individual sensor gets its own D-Bus path (not just the
hottest), using `BuildTempDbusPaths(..., chassis, isHottest=false)`.

### POWR block (`PushPowrSensorsToDbus`)

Each record is 22 bytes. `functionalID` (byte 4) is converted to string and
looked up in `powerSensorName`. `SensorValue` is at bytes 20–21 in Watts. The
path is `chassisX_procY_<leaf>` for proc-scoped sensors; the `system` function
ID is published as `chassisX_total_power`.

### CAPS block (`PushCapsSensorsToDbus`)

Each record is 14 bytes. `CurrentPowerReading` (bytes 2–3) is published to the
chassis total power path `chassisX_total_power`. The system-wide `total_power`
(with `TotalPower` purpose) is the sum over all chassis and is published by the
Manager.

### EXTN block (`PushExtnSensorsToDbus`)

Each record is 12 bytes. Only `EXTN_LABEL_PWRP` and `EXTN_LABEL_PWRM` IDs are
handled; the power value is the last 2 bytes of the 6-byte value field, with
DC→AC derating applied. Paths are:

- `chassisX_procY_chiplet_power` (`EXTN_LABEL_PWRP`)
- `chassisX_procY_chiplet_mem_power` (`EXTN_LABEL_PWRM`)

---

## Chassis Association

On the **first** write for any sensor path, `setChassisAssociation()` is called
with `{"all_sensors"}`. This creates an
`xyz.openbmc_project.Association.Definitions` object on the same D-Bus path
linking the sensor back to the chassis inventory item of the chassis the OCC
belongs to: `/xyz/openbmc_project/inventory/system/chassisX` (built from the
chassis number, see `OccDBusSensors::getChassisPath()`). The system-wide
`total_power` sensor is associated with `chassis0`.

The guard against duplicate association calls is `statusObject.existingSensors`
— a `std::map<std::string, unsigned int>` keyed by sensor path.

---

## Sensor Lifecycle

| Event                    | Effect                                                                                                                                 |
| ------------------------ | -------------------------------------------------------------------------------------------------------------------------------------- |
| First poll with new path | D-Bus object created; chassis association set; path added to `existingSensors`                                                         |
| Subsequent polls         | Only the `value` and `functional` properties are updated                                                                               |
| OCC goes inactive        | `setSensorValueToNaN()` called by `OccManager`; `setOperationalStatus(false)` called by `OccStatus` for all paths in `existingSensors` |
| OCC returns active       | Normal poll cycle resumes; values and status are restored                                                                              |
