#include "config.h"

#include "occ_chassis.hpp"

#include "utils.hpp"

#include <phosphor-logging/lg2.hpp>

namespace open_power
{
namespace occ
{

bool ChassisObject::allOccsActive() const
{
    return !occObjects.empty() &&
           std::all_of(occObjects.begin(), occObjects.end(),
                       [](const auto& o) { return o->occActive(); });
}

void ChassisObject::onOccActiveChanged(bool status)
{
    if (status)
    {
        // Chassis is up only when every OCC on it is active.
        active = allOccsActive();
        if (active && managerCallback)
        {
            managerCallback(chassis, true);
        }
    }
    else
    {
        if (active)
        {
            // If one of the OCC is no longer active then the
            // chassis can't be considered to be fully active
            active = false;
            if (managerCallback)
            {
                managerCallback(chassis, false);
            }
        }
    }
}

bool ChassisObject::isSensorResolved(
    std::set<uint8_t>& queuedActiveState,
    std::function<void(instanceID)> checkSensor)
{
    OccObject& occ = *occObjects.front();
    if (occ.occActive() || occ.getPldmSensorReceived())
        return true;

    auto instance = occ.getOccInstanceID();
    auto match = queuedActiveState.find(instance);
    if (match != queuedActiveState.end())
    {
        queuedActiveState.erase(match);
        lg2::info(
            "ChassisObject::isSensorResolved: OCC{INST} is ACTIVE (queued)",
            "INST", instance);
        occ.occActive(true);
        return true;
    }

    if (checkSensor)
    {
        checkSensor(instance);
    }

    return false;
}

void ChassisObject::deactivateAll()
{
    for (auto& obj : occObjects)
    {
        if (obj->occActive())
            obj->occActive(false);
    }
    active = false;
}

void ChassisObject::setSensorsToNaN()
{
    for (auto& obj : occObjects)
    {
        if (!obj->occActive())
            obj->setSensorValueToNaN();
    }
}

void ChassisObject::setSensorToNaN(instanceID instance)
{
    for (auto& obj : occObjects)
    {
        if (obj->getOccInstanceID() == instance)
        {
            obj->setSensorValueToNaN();
            break;
        }
    }
}

void ChassisObject::setOccActive(instanceID instance, bool occActive)
{
    for (auto& obj : occObjects)
    {
        if (obj->getOccInstanceID() == instance)
        {
            obj->occActive(occActive);
            break;
        }
    }
}

void ChassisObject::setPldmSensorReceived(instanceID instance, bool received)
{
    for (auto& obj : occObjects)
    {
        if (obj->getOccInstanceID() == instance)
        {
            obj->setPldmSensorReceived(received);
            break;
        }
    }
}

bool ChassisObject::getPldmSensorReceived(instanceID instance) const
{
    for (const auto& obj : occObjects)
    {
        if (obj->getOccInstanceID() == instance)
            return obj->getPldmSensorReceived();
    }
    return false;
}

void ChassisObject::poll()
{
    for (auto& obj : occObjects)
    {
        if (!obj->occActive())
        {
            obj->setSensorValueToNaN();
            continue;
        }
        obj->PollHandler();
    }
}

void ChassisObject::updateThrottle(bool isThrottled, uint8_t reason)
{
    for (auto& obj : occObjects)
        obj->updateThrottle(isThrottled, reason);
}

void ChassisObject::sendAmbient(uint8_t ambient, uint16_t altitude)
{
    for (auto& obj : occObjects)
    {
        if (obj->occActive())
            obj->sendAmbient(ambient, altitude);
    }
}

void ChassisObject::updateProcAssociations()
{
    for (auto& obj : occObjects)
    {
        if (obj->getProcPath().empty())
            obj->updateProcAssociation();
    }
}

CmdStatus ChassisObject::setModeData(SysPwrMode mode, uint16_t oemModeData)
{
    modeData = ModeData{mode, oemModeData};
    modePending = true;
    return sendPendingData();
}

CmdStatus ChassisObject::setIpsData(
    const std::optional<powermode::IpsConfig>& cfg)
{
    ipsData = cfg;
    // No IPS data to send when IPS is not allowed (ECO modes)
    ipsPending = cfg.has_value();
    return sendPendingData();
}

CmdStatus ChassisObject::sendPendingData()
{
    if (occObjects.empty() || !getMasterOcc().isCmdReady())
    {
        // Nothing to do until the master OCC is ready
        lg2::debug(
            "ChassisObject::sendPendingData: chassis{CH} master OCC not ready",
            "CH", chassis);
        return CmdStatus::SUCCESS;
    }

    if (modePending && modeData)
    {
        CmdStatus status = sendModeCmd(*modeData);
        if (status != CmdStatus::SUCCESS)
        {
            // IPS data is only sent after a successful mode change, so don't
            // keep it pending either
            modePending = false;
            ipsPending = false;
            return status;
        }
        modePending = false;
    }

    // IPS data is only sent after a successful mode change
    if (ipsPending && ipsData)
    {
        CmdStatus status = sendIpsCmd(*ipsData);
        if (status != CmdStatus::SUCCESS)
        {
            return status;
        }
        ipsPending = false;
    }

    return CmdStatus::SUCCESS;
}

CmdStatus ChassisObject::sendModeCmd(const ModeData& data)
{
    std::vector<std::uint8_t> cmd, rsp;
    cmd.reserve(9);
    cmd.push_back(uint8_t(CmdType::SET_MODE_AND_STATE));
    cmd.push_back(0x00); // Data Length (2 bytes)
    cmd.push_back(0x06);
    cmd.push_back(0x30); // Data (Version)
    cmd.push_back(uint8_t(OccState::NO_CHANGE));
    cmd.push_back(uint8_t(data.mode));
    cmd.push_back(data.oemModeData >> 8);   // Mode Data (Freq Point)
    cmd.push_back(data.oemModeData & 0xFF); //
    cmd.push_back(0x00);                    // reserved

    OccObject& master = getMasterOcc();
    lg2::info(
        "ChassisObject::sendModeCmd: SET_MODE({MODE},{DATA}) command to chassis{CH} OCC{INST} ({LEN} bytes)",
        "MODE", uint8_t(data.mode), "DATA", data.oemModeData, "CH", chassis,
        "INST", master.getOccInstanceID(), "LEN", cmd.size());
    CmdStatus status = master.sendCmd(cmd, rsp);
    if (status == CmdStatus::SUCCESS)
    {
        if (rsp.size() == 5)
        {
            if (RspStatus::SUCCESS != RspStatus(rsp[2]))
            {
                lg2::error(
                    "ChassisObject::sendModeCmd: chassis{CH} SET MODE failed with status {STATUS}",
                    "CH", chassis, "STATUS", lg2::hex, rsp[2]);
                dump_hex(rsp);
                status = CmdStatus::FAILURE;
            }
        }
        else
        {
            lg2::error(
                "ChassisObject::sendModeCmd: chassis{CH} INVALID SET MODE response",
                "CH", chassis);
            dump_hex(rsp);
            status = CmdStatus::FAILURE;
        }
    }
    else
    {
        lg2::error(
            "ChassisObject::sendModeCmd: chassis{CH} SET_MODE FAILED with status={STATUS}",
            "CH", chassis, "STATUS", lg2::hex, uint8_t(status));
    }

    return status;
}

CmdStatus ChassisObject::sendIpsCmd(const powermode::IpsConfig& ips)
{
    std::vector<std::uint8_t> cmd, rsp;
    cmd.reserve(12);
    cmd.push_back(uint8_t(CmdType::SET_CONFIG_DATA));
    cmd.push_back(0x00);                 // Data Length (2 bytes)
    cmd.push_back(0x09);                 //
    cmd.push_back(0x11);                 // Config Format: IPS Settings
    cmd.push_back(0x00);                 // Version
    cmd.push_back(ips.enabled ? 1 : 0);  // IPS Enable
    cmd.push_back(ips.enterTime >> 8);   // Enter Delay Time
    cmd.push_back(ips.enterTime & 0xFF); //
    cmd.push_back(ips.enterUtil);        // Enter Utilization
    cmd.push_back(ips.exitTime >> 8);    // Exit Delay Time
    cmd.push_back(ips.exitTime & 0xFF);  //
    cmd.push_back(ips.exitUtil);         // Exit Utilization

    OccObject& master = getMasterOcc();
    lg2::info("ChassisObject::sendIpsCmd: SET_CFG_DATA[IPS] "
              "command to chassis{CH} OCC{INST} ({LEN} bytes)",
              "CH", chassis, "INST", master.getOccInstanceID(), "LEN",
              cmd.size());
    CmdStatus status = master.sendCmd(cmd, rsp);
    if (status == CmdStatus::SUCCESS)
    {
        if (rsp.size() == 5)
        {
            if (RspStatus::SUCCESS != RspStatus(rsp[2]))
            {
                lg2::error(
                    "ChassisObject::sendIpsCmd: chassis{CH} SET_CFG_DATA[IPS] failed with status {STATUS}",
                    "CH", chassis, "STATUS", lg2::hex, rsp[2]);
                dump_hex(rsp);
                status = CmdStatus::FAILURE;
            }
        }
        else
        {
            lg2::error(
                "ChassisObject::sendIpsCmd: chassis{CH} INVALID SET_CFG_DATA[IPS] response",
                "CH", chassis);
            dump_hex(rsp);
            status = CmdStatus::FAILURE;
        }
    }
    else
    {
        lg2::error(
            "ChassisObject::sendIpsCmd: chassis{CH} SET_CFG_DATA[IPS] with status={STATUS}",
            "CH", chassis, "STATUS", lg2::hex, uint8_t(status));
    }

    return status;
}

void ChassisObject::collectDumpData(nlohmann::json& data)
{
    for (auto& obj : occObjects)
    {
        nlohmann::json occData;
        auto instance = obj->getOccInstanceID();
        std::string occName = "occ" + std::to_string(instance);

        if (obj->occActive())
        {
            occData["occState"] = "ACTIVE";
            occData["occRole"] = obj->isMasterOcc() ? "MASTER" : "SECONDARY";
            occData["occHwmonPath"] = obj->getHwmonPath().generic_string();

            // POLL command
            std::vector<uint8_t> cmd = {0x00, 0x00, 0x01, 0x20};
            std::vector<uint8_t> rsp;
            obj->sendCmd(cmd, rsp);
            if (rsp.size() > 5)
            {
                rsp.erase(rsp.begin(), rsp.begin() + 5);
                occData["pollResponse"] = utils::hex_dump(rsp);
            }

            // WOF dynamic data
            cmd = {0x40, 0x00, 0x01, 0x01};
            rsp.clear();
            obj->sendCmd(cmd, rsp);
            if (rsp.size() > 5)
            {
                rsp.erase(rsp.begin(), rsp.begin() + 5);
                occData["wofDataDynamic"] = utils::hex_dump(rsp);
            }

            // WOF static data
            cmd = {0x40, 0x00, 0x01, 0x0A};
            rsp.clear();
            obj->sendCmd(cmd, rsp);
            if (rsp.size() > 5)
            {
                rsp.erase(rsp.begin(), rsp.begin() + 5);
                occData["wofDataStatic"] = utils::hex_dump(rsp);
            }
        }
        else
        {
            occData["occState"] = "NOT ACTIVE";
        }

        data[occName] = occData;
    }
}

void ChassisObject::validateOccMaster(
    std::unique_ptr<open_power::occ::powermode::PowerMode>& pmode)
{
    int masterInstance = -1;

    for (auto& obj : occObjects)
    {
        auto instance = obj->getOccInstanceID();

        if (!obj->occActive() && !utils::isHostRunning())
        {
            lg2::warning(
                "ChassisObject::validateOccMaster: HOST is not running (OCC{INST})",
                "INST", instance);
            return;
        }

        if (obj->isMasterOcc())
        {
#ifndef ENABLE_APP_POLL_SUPPORT
            obj->addPresenceWatchMaster();
#endif
            if (masterInstance == -1)
            {
                masterInstance = instance;
            }
            else
            {
                lg2::error(
                    "ChassisObject::validateOccMaster: Multiple OCC masters on "
                    "chassis{CH}! ({MAST1} and {MAST2})",
                    "CH", chassis, "MAST1", masterInstance, "MAST2", instance);
                obj->deviceError(Error::Descriptor(PRESENCE_ERROR_PATH));
            }
        }
    }

    if (masterInstance < 0)
    {
        lg2::error("ChassisObject::validateOccMaster: Master OCC not found on "
                   "chassis{CH}! (of {NUM} OCCs)",
                   "CH", chassis, "NUM", occObjects.size());
        occObjects.front()->deviceError(Error::Descriptor(PRESENCE_ERROR_PATH));
    }
    else
    {
        lg2::info(
            "ChassisObject::validateOccMaster: OCC{INST} is master on chassis{CH}",
            "INST", masterInstance, "CH", chassis);
        pmode->updateDbusSafeMode(false);
    }
}

} // namespace occ
} // namespace open_power
