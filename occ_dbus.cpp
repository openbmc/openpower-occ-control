#include "occ_dbus.hpp"

#include "utils.hpp"

#include <phosphor-logging/lg2.hpp>

#include <cmath>
#include <iostream>
#include <limits>

namespace open_power
{
namespace occ
{
namespace dbus
{

bool OccDBusSensors::setMaxValue(const std::string& path, double value)
{
    if (path.empty())
    {
        return false;
    }

    if (!sensors.contains(path))
    {
        sensors.emplace(
            path, std::make_unique<SensorIntf>(utils::getBus(), path.c_str()));
    }

    sensors.at(path)->maxValue(value);
    return true;
}

double OccDBusSensors::getMaxValue(const std::string& path) const
{
    if (sensors.find(path) != sensors.end())
    {
        return sensors.at(path)->maxValue();
    }

    throw std::invalid_argument("Failed to get MaxValue property.");
}

bool OccDBusSensors::setMinValue(const std::string& path, double value)
{
    if (path.empty())
    {
        return false;
    }

    if (!sensors.contains(path))
    {
        sensors.emplace(
            path, std::make_unique<SensorIntf>(utils::getBus(), path.c_str()));
    }

    sensors.at(path)->minValue(value);
    return true;
}

double OccDBusSensors::getMinValue(const std::string& path) const
{
    if (sensors.find(path) != sensors.end())
    {
        return sensors.at(path)->minValue();
    }

    throw std::invalid_argument("Failed to get MinValue property.");
}

bool OccDBusSensors::setValue(const std::string& path, double value)
{
    if (path.empty())
    {
        return false;
    }

    if (!sensors.contains(path))
    {
        sensors.emplace(
            path, std::make_unique<SensorIntf>(utils::getBus(), path.c_str()));
    }

    sensors.at(path)->value(value);
    return true;
}

double OccDBusSensors::getValue(const std::string& path) const
{
    if (sensors.find(path) != sensors.end())
    {
        return sensors.at(path)->value();
    }

    throw std::invalid_argument("Failed to get Value property.");
}

bool OccDBusSensors::setUnit(const std::string& path, const std::string& value)
{
    if (path.empty())
    {
        return false;
    }

    if (!sensors.contains(path))
    {
        sensors.emplace(
            path, std::make_unique<SensorIntf>(utils::getBus(), path.c_str()));
    }

    try
    {
        sensors.at(path)->unit(SensorIntf::convertUnitFromString(value));
    }
    catch (const std::exception& e)
    {
        lg2::error("set Unit property failed: error={ERR}", "ERR", e.what());
        return false;
    }

    return true;
}

std::string OccDBusSensors::getUnit(const std::string& path) const
{
    if (sensors.find(path) != sensors.end())
    {
        try
        {
            return SensorIntf::convertUnitToString(sensors.at(path)->unit());
        }
        catch (const std::exception& e)
        {
            lg2::error("get Unit property failed: error={ERR}", "ERR",
                       e.what());
        }
    }

    throw std::invalid_argument("Failed to get Unit property.");
}

bool OccDBusSensors::setOperationalStatus(const std::string& path, bool value)
{
    if (path.empty())
    {
        return false;
    }

    if (!operationalStatus.contains(path))
    {
        operationalStatus.emplace(path, std::make_unique<OperationalStatusIntf>(
                                            utils::getBus(), path.c_str()));
    }

    operationalStatus.at(path)->functional(value);
    return true;
}

bool OccDBusSensors::getOperationalStatus(const std::string& path) const
{
    if (operationalStatus.find(path) != operationalStatus.end())
    {
        return operationalStatus.at(path)->functional();
    }

    throw std::invalid_argument("Failed to get OperationalStatus property.");
}

void OccDBusSensors::setChassisAssociation(
    const std::string& path, const std::vector<std::string>& fTypes,
    chassisID chassis)
{
    using AssociationsEntry = std::tuple<std::string, std::string, std::string>;
    using AssociationsProperty = std::vector<AssociationsEntry>;
    using PropVariant = sdbusplus::xyz::openbmc_project::Association::server::
        Definitions::PropertiesVariant;

    const std::string chassisPath = getChassisPath(chassis);

    AssociationsProperty associations;
    for (const auto& fType : fTypes)
    {
        associations.emplace_back("chassis", fType, chassisPath);
    }
    PropVariant value{std::move(associations)};

    std::map<std::string, PropVariant> properties;
    properties.emplace("Associations", std::move(value));

    chassisAssociations.emplace(
        path, std::make_unique<AssociationIntf>(utils::getBus(), path.c_str(),
                                                properties));
}

std::string OccDBusSensors::getChassisPath(chassisID chassis)
{
    // Chassis inventory objects are named chassis<N> (chassis 0 is the patch
    // panel; processor chassis start at 1).
    return std::string(CHASSIS_INVENTORY_ROOT) + std::to_string(chassis);
}

std::string OccDBusSensors::getChassisTotalPowerPath(chassisID chassis)
{
    return std::string(OCC_SENSORS_ROOT) + "/power/" + CHASSIS_NAME +
           std::to_string(chassis) + "_total_power";
}

std::string OccDBusSensors::getSystemTotalPowerPath()
{
    return std::string(OCC_SENSORS_ROOT) + "/power/total_power";
}

void OccDBusSensors::updateSystemTotalPower(
    const std::vector<chassisID>& chassisList)
{
    if (chassisList.empty())
    {
        return;
    }

    double total = 0;
    bool allValid = true;

    for (const auto chassis : chassisList)
    {
        auto it = sensors.find(getChassisTotalPowerPath(chassis));
        if (it == sensors.end())
        {
            // This chassis has not reported its power yet
            allValid = false;
            break;
        }

        // Chassis that are not active publish NaN
        const double value = it->second->value();
        if (std::isnan(value))
        {
            allValid = false;
            break;
        }
        total += value;
    }

    // If any chassis power is unavailable, NaN will be reported
    const auto path = getSystemTotalPowerPath();
    const bool firstPublish = !sensors.contains(path);

    setUnit(path, "xyz.openbmc_project.Sensor.Value.Unit.Watts");
    setValue(path, allValid ? total : std::numeric_limits<double>::quiet_NaN());
    setOperationalStatus(path, true);
    if (firstPublish)
    {
        setPurpose(
            path,
            "xyz.openbmc_project.Sensor.Purpose.SensorPurpose.TotalPower");
        // Chassis 0 represents the full system (patch panel)
        setChassisAssociation(path, {"all_sensors"}, 0);
    }
}

bool OccDBusSensors::hasDvfsTemp(const std::string& path) const
{
    return dvfsTemps.find(path) != dvfsTemps.end();
}

void OccDBusSensors::setDvfsTemp(const std::string& path, double value)
{
    dvfsTemps[path] =
        std::make_unique<SensorIntf>(utils::getBus(), path.c_str());
    dvfsTemps[path]->value(value);
}

bool OccDBusSensors::hasTcontrolTemp(const std::string& path) const
{
    return tcontrolTemps.find(path) != tcontrolTemps.end();
}

void OccDBusSensors::setTcontrolTemp(const std::string& path, double value)
{
    tcontrolTemps[path] =
        std::make_unique<SensorIntf>(utils::getBus(), path.c_str());
    tcontrolTemps[path]->value(value);
}

bool OccDBusSensors::setPurpose(const std::string& path,
                                const std::string& value)
{
    if (path.empty())
    {
        return false;
    }

    if (!purposes.contains(path))
    {
        purposes.emplace(
            path, std::make_unique<PurposeIntf>(utils::getBus(), path.c_str()));
        try
        {
            std::set<sdbusplus::common::xyz::openbmc_project::sensor::Purpose::
                         SensorPurpose>
                pSet{sdbusplus::common::xyz::openbmc_project::sensor::Purpose::
                         convertSensorPurposeFromString(value)};
            purposes.at(path)->purpose(pSet);
        }
        catch (const std::exception& e)
        {
            lg2::error(
                "set SensorPurpose property failed for {PATH}: error={ERR}",
                "PATH", path, "ERR", e.what());
            return false;
        }
    }

    return true;
}

} // namespace dbus
} // namespace occ
} // namespace open_power
