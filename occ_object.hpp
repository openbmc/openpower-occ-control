#pragma once
#include "config.h"

#include "occ_command.hpp"
#include "occ_events.hpp"
#include "occ_poll_handler.hpp"
#include "powercap.hpp"
#include "powermode.hpp"
#include "utils.hpp"
#ifdef ENABLE_APP_POLL_SUPPORT
#include "occ_poll_app_handler.hpp"
#else
#include "occ_device.hpp"
#include "occ_poll_kernel_handler.hpp"
#endif

#include <org/open_power/Control/Host/server.hpp>
#include <org/open_power/OCC/Status/server.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/server/object.hpp>
#include <sdeventplus/event.hpp>
#include <sdeventplus/utility/timer.hpp>
#include <xyz/openbmc_project/Control/Power/Throttle/server.hpp>

#include <functional>

namespace open_power
{
namespace occ
{

class Manager;
namespace Base = sdbusplus::org::open_power::OCC::server;
using Interface = sdbusplus::server::object_t<Base::Status>;

namespace xyzBase = sdbusplus::xyz::openbmc_project::Control::Power::server;
using ThrottleInterface = sdbusplus::server::object_t<xyzBase::Throttle>;

// IPMID's host control application
namespace Control = sdbusplus::org::open_power::Control::server;

// For waiting on signals
namespace sdbusRule = sdbusplus::match_rules;

// OCC status instance. Ex. for "occ0", the instance is 0
using instanceID = unsigned int;

// IPMI sensor ID for a given OCC instance
using sensorID = uint8_t;

// Human readable sensor name for DBus tree. E.g. "CPU0_OCC"
using sensorName = std::string;

// OCC sensors definitions in the map
using sensorDefs = std::tuple<sensorID, sensorName>;

const uint8_t THROTTLED_NONE = 0x00;
const uint8_t THROTTLED_POWER = 0x01;
const uint8_t THROTTLED_THERMAL = 0x02;
const uint8_t THROTTLED_SAFE = 0x04;
const uint8_t THROTTLED_ALL = 0xFF;

/** @class OccObject
 *  @brief Implementation of OCC Active Status
 */
class OccObject : public Interface
{
  public:
    OccObject() = delete;
    ~OccObject() = default;
    OccObject(const OccObject&) = delete;
    OccObject& operator=(const OccObject&) = delete;
    OccObject(OccObject&&) = delete;
    OccObject& operator=(OccObject&&) = delete;

    /** @brief Constructs the OccObject and
     *         the underlying device object
     *
     *  @param[in] event    - sd_event unique pointer reference
     *  @param[in] path     - DBus object path
     *  @param[in] manager  - OCC manager instance
     *  @param[in] chassisNum - chassis identifier for this OCC
     *  @param[in] callBack - Callback handler to invoke during
     *                        property change
     *  @param[in] resetCallBack - callback handler to invoke for resetting the
     *                             OCC if PLDM is the host communication
     *                             protocol
     *  @param[in] activeCallBack - callback handler to invoke when this master
     *                              OCC reaches ACTIVE state and can accept
     *                              commands. Returns the status of the
     *                              commands the owner sent as a result.
     */
    OccObject(
        [[maybe_unused]] EventPtr& event, const char* path, Manager& managerRef,
        [[maybe_unused]] std::unique_ptr<powermode::PowerMode>& powerModeRef,
        chassisID chassisNum = DEFAULT_CHASSIS,
        std::function<void(chassisID, bool)> callBack = nullptr,
        std::function<void(chassisID)> resetCallBack = nullptr,
        std::function<CmdStatus()> activeCallBack = nullptr) :
        Interface(utils::getBus(), getDbusPath(path).c_str(),
                  Interface::action::defer_emit),
        path(path), chassisCallback(callBack), instance(getInstance(path)),
        chassis(chassisNum), manager(managerRef),
#ifndef ENABLE_APP_POLL_SUPPORT
        device(event,
               fs::path(DEV_PATH) /
                   fs::path(sysfsName + "." + std::to_string(instance + 1)),
               managerRef, *this, powerModeRef, instance),
#endif
        occPollObj(*this, instance, chassisNum),
        hostControlSignal(
            utils::getBus(),
            sdbusRule::type::signal() + sdbusRule::member("CommandComplete") +
                sdbusRule::path("/org/open_power/control/host0") +
                sdbusRule::interface("org.open_power.Control.Host") +
                sdbusRule::argN(0, Control::convertForMessage(
                                       Control::Host::Command::OCCReset)),
            std::bind(std::mem_fn(&OccObject::hostControlEvent), this,
                      std::placeholders::_1)),
        occCmd((fs::path(OCC_CONTROL_ROOT) /
                (std::string(CHASSIS_NAME) + std::to_string(chassisNum)) /
                (std::string(OCC_NAME) + std::to_string(instance)))
                   .c_str()),
        sdpEvent(sdeventplus::Event::get_default()),
        safeStateDelayTimer(
            sdeventplus::utility::Timer<sdeventplus::ClockId::Monotonic>(
                sdpEvent, std::bind(&OccObject::safeStateDelayExpired, this))),
        resetCallBack(resetCallBack), activeCallBack(activeCallBack)
    {
        // Announce that we are ready
        this->emit_object_added();

        MyPollHandler = &occPollObj;
    }

    /** @brief Since we are overriding the setter-occActive but not the
     *         getter-occActive, we need to have this using in order to
     *         allow passthrough usage of the getter-occActive
     */
    using Base::Status::occActive;

    /** @brief SET OccActive to True or False
     *
     *  @param[in] value - Intended value
     *
     *  @return          - Updated value of the property
     */
    bool occActive(bool value) override;

#ifndef ENABLE_APP_POLL_SUPPORT
    /** @brief Starts OCC error detection */
    inline void addErrorWatch()
    {
        return device.addErrorWatch();
    }

    /** @brief Stops OCC error detection */
    inline void removeErrorWatch()
    {
        return device.removeErrorWatch();
    }

    /** @brief Starts to watch how many OCCs are present on the master */
    inline void addPresenceWatchMaster()
    {
        return device.addPresenceWatchMaster();
    }
#endif

    /** @brief Gets the occ instance number */
    unsigned int getOccInstanceID()
    {
        return instance;
    }

    /** @brief True when this OCC has reached ACTIVE state and can accept
     *         commands (cleared when the OCC is deactivated or has an error)
     */
    bool isCmdReady() const
    {
        return cmdReady;
    }

    /** @brief Gets the OCC dbus object path */
    const std::string& getPath() const
    {
        return path;
    }

    /** @brief Is this OCC the master OCC */
    bool isMasterOcc()
    {
#ifdef ENABLE_APP_POLL_SUPPORT
        // Under app polling there is only one OCC, so it is always the master.
        return instance == 0;
#else
        return device.master();
#endif
    }

    /** @brief Read OCC POLL data(by trigger kernel or by direct OCC cmd) */
    void PollHandler();

    /** @brief Called when device errors are detected
     *
     * @param[in] d - description of the error that occurred
     */
    void deviceError(Error::Descriptor d = Error::Descriptor());

    /** @brief Handle additional tasks when the OCCs reach active state */
    void occsWentActive();

    /** @brief Send Ambient & Altitude data to OCC
     *
     *  @param[in] ambient - temperature to send (0xFF will force read
     *                       of current temperature and altitude)
     *  @param[in] altitude - altitude to send (0xFFFF = unavailable)
     *
     *  @return SUCCESS on success
     */
    CmdStatus sendAmbient(const uint8_t ambient = 0xFF,
                          const uint16_t altitude = 0xFFFF);

    /** @brief Set flag indicating if PLDM sensor has been received
     *
     *  @param[in] wasReceived - true if PLDM sensor was read
     */
    void setPldmSensorReceived(const bool wasReceived)
    {
        pldmSensorStateReceived = wasReceived;
    }

    /** @brief Read flag indicating if PLDM sensor has been read
     *
     *  @return true if sensor has been read
     */
    bool getPldmSensorReceived()
    {
        return pldmSensorStateReceived;
    }

    /** @brief Return the HWMON path for this OCC
     *
     *  @return path or empty path if not found
     */
    fs::path getHwmonPath();

    /** @brief Update the processor path associated with this OCC
     */
    void updateProcAssociation()
    {
        readProcAssociation();
        if (nullptr != throttleHandle)
        {
            throttleHandle.reset();
        }
        if (!procPath.empty())
        {
            throttleHandle = std::make_unique<ThrottleInterface>(
                utils::getBus(), procPath.c_str());
        }
    }

    /** @brief Return the processor path associated with this OCC
     *
     *  @return procPath (empty if not yet resolved)
     */
    const std::string& getProcPath() const
    {
        return procPath;
    }

    /** @brief Update the processor throttle status on dbus
     */
    void updateThrottle(const bool isThrottled, const uint8_t reason);

    /**
     * @brief Set all sensor values of this OCC to NaN.
     * @param[in] id - Id of the OCC.
     * */
    void setSensorValueToNaN() const;

    /** @brief Set all sensor values of this OCC to NaN and non functional.
     *
     *  @param[in] id - Id of the OCC.
     */
    void setSensorValueToNonFunctional() const;

    /** @brief Send a raw command to this OCC and return the response.
     *
     *  Delegates to occCmd.send(). Used by ChassisObject::collectDumpData()
     *  to collect poll and WOF debug data without exposing occCmd directly.
     *
     *  @param[in]  command  - command bytes to send
     *  @param[out] response - response bytes received
     *  @return CmdStatus result
     */
    CmdStatus sendCmd(const std::vector<std::uint8_t>& command,
                      std::vector<std::uint8_t>& response)
    {
        return occCmd.send(command, response);
    }

    /** @brief Store the existing OCC sensors on D-BUS */
    std::map<std::string, uint32_t> existingSensors;

  private:
    /** @brief OCC dbus object path */
    std::string path;

    /** @brief Processor path associated with this OCC */
    std::string procPath;

    /** @brief Callback into the owning ChassisObject when occActive changes.
     *  Bound to ChassisObject::onOccActiveChanged at construction time.
     */
    std::function<void(chassisID, bool)> chassisCallback;

    /** @brief OCC instance number within the chassis */
    unsigned int instance;

    /** @brief chassis identifier for this OCC */
    chassisID chassis;

    /** @brief The last state read from the OCC */
    unsigned int lastState = 0;

    /** @brief The last OCC read status (0 = no error) */
    int lastOccReadStatus = 0;

    /** @brief Number of retry attempts to open file and update state. */
    const unsigned int occReadRetries = 1;

    /** @brief Current number of retries attempted towards occReadRetries. */
    size_t currentOccReadRetriesCount = 0;

    /** @brief The Trigger to indicate OCC State is valid or not. */
    bool stateValid = false;

    /** @brief The Trigger to indicate OCC sensors are valid or not. */
    bool sensorsValid = false;

    /** @brief True once PCAP bounds have been read from the first successful
     *         poll after the OCC becomes active. Reset when the OCC goes
     *         inactive so bounds are re-read on the next activation. */
    bool pcapBoundsUpdated = false;

    /** @brief OCC instance to Sensor definitions mapping */
    static const std::map<instanceID, sensorDefs> sensorMap;

    /** @brief OCC manager object */
    const Manager& manager;

    /** @brief OCC device object to do bind and unbind */
    OccPollHandler* MyPollHandler = nullptr;

#ifdef ENABLE_APP_POLL_SUPPORT
    OccPollAppHandler occPollObj;
#else
    /** @brief OCC device object to do bind and unbind */
    Device device;
    OccPollKernelHandler occPollObj;
#endif

    /** @brief Subscribe to host control signal
     *
     *  Once the OCC reset is requested, BMC sends that message to host.
     *  If the host does not ack the message, then there would be a timeout
     *  and we need to catch that to log an error
     **/
    sdbusplus::match hostControlSignal;

    /** @brief Command object to send commands to the OCC */
    OccCommand occCmd;

    /** @brief timer event */
    sdeventplus::Event sdpEvent;

    /** @brief hwmon path for this OCC */
    fs::path hwmonPath;

    /** @brief flag indicating if the OCC sensor has been received */
    bool pldmSensorStateReceived = false;

    /** @brief Callback function on host control signals
     *
     *  @param[in]  msg - Data associated with subscribed signal
     */
    void hostControlEvent(sdbusplus::message_t& msg);

    /** @brief Sends a message to host control command handler to reset OCC
     */
    void resetOCC();

    /** @brief Handles all activation work when occActive transitions to true.
     *  Called by occActive(bool). Returns the new occActive state.
     */
    bool occActivated();

    /** @brief Handles all deactivation work when occActive transitions to
     * false. Called by occActive(bool).
     */
    void occDeactivated();

    /** @brief Determines the instance ID by specified object path.
     *  @param[in]  path  Estimated OCC Dbus object path
     *  @return  Instance number
     */
    static int getInstance(const std::string& path)
    {
        return (path.empty() ? 0 : path.back() - '0');
    }

    /**
     * @brief Timer that is started when OCC is detected to be in safe mode
     */
    sdeventplus::utility::Timer<sdeventplus::ClockId::Monotonic>
        safeStateDelayTimer;

    /** @brief Callback for timer that is started when OCC was detected to be in
     * safe mode. Called to verify and then disable and reset the OCCs.
     */
    void safeStateDelayExpired();

    /** @brief Callback for timer that is started when OCC state
     * was not able to be read. Called to attempt another read when needed.
     */
    void occReadStateNow();

    /** @brief Override the sensor name with name from the definition.
     *  @param[in]  estimatedPath - Estimated OCC Dbus object path
     *  @return  Fixed OCC DBus object path
     */
    static std::string getDbusPath(const std::string& estimatedPath)
    {
        if (!estimatedPath.empty())
        {
            auto it = sensorMap.find(getInstance(estimatedPath));
            if (sensorMap.end() != it)
            {
                auto& name = std::get<1>(it->second);
                if (!name.empty() && name != "None")
                {
                    auto objectPath = fs::path(estimatedPath);
                    objectPath.replace_filename(name);
                    return objectPath.string();
                }
            }
        }

        return estimatedPath;
    }

    std::function<void(chassisID)> resetCallBack = nullptr;

    /** @brief Callback into the owning ChassisObject when this master OCC
     *  reaches ACTIVE state and is ready to accept commands. */
    std::function<CmdStatus()> activeCallBack = nullptr;

    /** @brief True once the (master) OCC state is ACTIVE; commands can be sent
     */
    bool cmdReady = false;

    /** @brief Current throttle reason(s) for this processor */
    uint8_t throttleCause = THROTTLED_NONE;

    /** @brief Throttle interface for the processor associated with this OCC */
    std::unique_ptr<ThrottleInterface> throttleHandle;

    /** @brief Read the processor path associated with this OCC */
    void readProcAssociation();
};

} // namespace occ
} // namespace open_power
