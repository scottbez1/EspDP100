"""ALIENTEK DP100 power supply, connected to the USB host port of an ESP32."""

from esphome import automation
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_UPDATE_INTERVAL
from esphome.core import CORE
from esphome.types import ConfigType

CODEOWNERS = ["@scottbez1"]
DOMAIN = "dp100"

CONF_ON_MESSAGE = "on_message"
CONF_ON_READING = "on_reading"
CONF_SIMULATE = "simulate"
CONF_USB_CLIENT_ID = "usb_client_id"

USB_VID = 0x2E3C
USB_PID = 0xAF01

ns = cg.esphome_ns.namespace("dp100")
DP100 = ns.class_("DP100", cg.Component)
# Its base class is left out here, as naming it would need usb_host, which only exists on some chips
UsbLink = ns.class_("UsbLink", cg.Component)


def _is_simulated(config: ConfigType | None) -> bool:
    try:
        return cv.boolean((config or {}).get(CONF_SIMULATE, False))
    except cv.Invalid:
        return False  # The schema reports it


def AUTO_LOAD(config: ConfigType | None = None) -> list[str]:
    return [] if _is_simulated(config) else ["usb_host"]


def _validate_platform(config: ConfigType) -> ConfigType:
    if not config[CONF_SIMULATE] and not CORE.is_esp32:
        raise cv.Invalid(
            f"The DP100 needs an ESP32 with USB host. Use '{CONF_SIMULATE}: true' to try the screen without one."
        )
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(DP100),
            cv.GenerateID(CONF_USB_CLIENT_ID): cv.declare_id(UsbLink),
            # How often voltage and current are read
            cv.Optional(CONF_UPDATE_INTERVAL, default="100ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(
                    min=cv.TimePeriod(milliseconds=20),
                    max=cv.TimePeriod(milliseconds=2000),
                ),
            ),
            # Replaces the DP100 with a made up one
            cv.Optional(CONF_SIMULATE, default=False): cv.boolean,
            cv.Optional(CONF_ON_READING): automation.validate_automation({}),
            cv.Optional(CONF_ON_MESSAGE): automation.validate_automation({}),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_platform,
)

_CALLBACK_AUTOMATIONS = (
    automation.CallbackAutomation(CONF_ON_READING, "add_on_reading_callback"),
    automation.CallbackAutomation(
        CONF_ON_MESSAGE, "add_on_message_callback", [(cg.std_string, "x")]
    ),
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await automation.build_callback_automations(var, config, _CALLBACK_AUTOMATIONS)

    if config[CONF_SIMULATE]:
        cg.add_define("USE_DP100_SIMULATOR")
        return

    cg.add_define("USE_DP100_USB")
    link = cg.new_Pvariable(config[CONF_USB_CLIENT_ID], USB_VID, USB_PID)
    await cg.register_component(link, {})
    cg.add(var.set_usb_link(link))
