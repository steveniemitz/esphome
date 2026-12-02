from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import i2c, sensor
import esphome.config_validation as cv
import esphome.const as esphome_const
from esphome.const import (
    CONF_CALIBRATION,
    CONF_CURRENT,
    CONF_FREQUENCY,
    CONF_ID,
    CONF_INPUT,
    CONF_PHASE_ANGLE,
    CONF_POWER,
    CONF_RESET_PIN,
    CONF_TRIGGER_ID,
    CONF_VOLTAGE,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_FREQUENCY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_VOLTAGE,
    STATE_CLASS_MEASUREMENT,
    UNIT_AMPERE,
    UNIT_DEGREES,
    UNIT_HERTZ,
    UNIT_VOLT,
    UNIT_WATT,
)

STATE_CLASS_MEASUREMENT_ANGLE = getattr(
    esphome_const, "STATE_CLASS_MEASUREMENT_ANGLE", STATE_CLASS_MEASUREMENT
)

CONF_CT_CLAMPS = "ct_clamps"
CONF_PHASES = "phases"
CONF_PHASE_ID = "phase_id"
CONF_VARIANT = "variant"
CONF_UDP_STREAM_PORT = "udp_stream_port"

CONF_ON_UPDATE = "on_update"

VUE2_DEFAULT_CALIBRATION = 0.022
VUE3_DEFAULT_CALIBRATION = 0.01916125  # Stock Vue 3 V_MULT = 0.01916124554

CODEOWNERS = ["@flaviut", "@Maelstrom96", "@krconv"]
DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["sensor"]

emporia_vue_ns = cg.esphome_ns.namespace("emporia_vue")
EmporiaVueComponent = emporia_vue_ns.class_(
    "EmporiaVueComponent", cg.PollingComponent, i2c.I2CDevice
)
PhaseConfig = emporia_vue_ns.class_("PhaseConfig")
CTClampConfig = emporia_vue_ns.class_("CTClampConfig")

# Trigger fired after Emporia Vue sensors are updated
EmporiaVueUpdateTrigger = emporia_vue_ns.class_(
    "EmporiaVueUpdateTrigger", automation.Trigger.template()
)


PhaseInputWire = emporia_vue_ns.enum("PhaseInputWire")
PHASE_INPUT = {
    "BLACK": PhaseInputWire.BLACK,
    "RED": PhaseInputWire.RED,
    "BLUE": PhaseInputWire.BLUE,
}

CTInputPort = emporia_vue_ns.enum("CTInputPort")
CT_INPUT = {
    "A": CTInputPort.A,
    "B": CTInputPort.B,
    "C": CTInputPort.C,
    "1": CTInputPort.ONE,
    "2": CTInputPort.TWO,
    "3": CTInputPort.THREE,
    "4": CTInputPort.FOUR,
    "5": CTInputPort.FIVE,
    "6": CTInputPort.SIX,
    "7": CTInputPort.SEVEN,
    "8": CTInputPort.EIGHT,
    "9": CTInputPort.NINE,
    "10": CTInputPort.TEN,
    "11": CTInputPort.ELEVEN,
    "12": CTInputPort.TWELVE,
    "13": CTInputPort.THIRTEEN,
    "14": CTInputPort.FOURTEEN,
    "15": CTInputPort.FIFTEEN,
    "16": CTInputPort.SIXTEEN,
}

SCHEMA_CT_CLAMP = {
    cv.GenerateID(): cv.declare_id(CTClampConfig),
    cv.Required(CONF_PHASE_ID): cv.use_id(PhaseConfig),
    cv.Required(CONF_INPUT): cv.enum(CT_INPUT),
    cv.Optional(CONF_CALIBRATION, default=1.0): cv.positive_float,
    cv.Optional(CONF_POWER): sensor.sensor_schema(
        unit_of_measurement=UNIT_WATT,
        device_class=DEVICE_CLASS_POWER,
        state_class=STATE_CLASS_MEASUREMENT,
        accuracy_decimals=1,
    ),
    cv.Optional(CONF_CURRENT): sensor.sensor_schema(
        unit_of_measurement=UNIT_AMPERE,
        device_class=DEVICE_CLASS_CURRENT,
        state_class=STATE_CLASS_MEASUREMENT,
        accuracy_decimals=2,
    ),
}


def validate_phases(val):
    base_validated = cv.Schema(
        cv.ensure_list(
            {
                cv.Required(CONF_ID): cv.declare_id(PhaseConfig),
                cv.Required(CONF_INPUT): cv.enum(PHASE_INPUT),
                cv.Optional(CONF_CALIBRATION): cv.zero_to_one_float,
                cv.Optional(CONF_VOLTAGE): sensor.sensor_schema(
                    unit_of_measurement=UNIT_VOLT,
                    device_class=DEVICE_CLASS_VOLTAGE,
                    state_class=STATE_CLASS_MEASUREMENT,
                    accuracy_decimals=1,
                ),
                cv.Optional(CONF_FREQUENCY): sensor.sensor_schema(
                    unit_of_measurement=UNIT_HERTZ,
                    device_class=DEVICE_CLASS_FREQUENCY,
                    state_class=STATE_CLASS_MEASUREMENT,
                    accuracy_decimals=1,
                ),
                cv.Optional(CONF_PHASE_ANGLE): sensor.sensor_schema(
                    unit_of_measurement=UNIT_DEGREES,
                    state_class=STATE_CLASS_MEASUREMENT_ANGLE,
                    accuracy_decimals=0,
                ),
            }
        )
    )(val)

    if len(base_validated) < 1:
        raise cv.Invalid("At least 1 phase must be configured")

    if len(base_validated) > 3:
        raise cv.Invalid("No more than 3 phases are supported")

    inputs = [phase[CONF_INPUT] for phase in base_validated]
    if len(inputs) != len(set(inputs)):
        raise cv.Invalid("Only one entry per input color is allowed")

    for i, phase in enumerate(base_validated):
        input_wire = phase[CONF_INPUT]
        if input_wire == "BLACK":
            if CONF_PHASE_ANGLE in phase:
                raise cv.Invalid(
                    "Phase angle is not supported for the black wire, only for the "
                    "red and blue wires",
                    path=[i, CONF_PHASE_ANGLE],
                )
        elif input_wire in {"RED", "BLUE"}:
            if CONF_FREQUENCY in phase:
                raise cv.Invalid(
                    "Frequency is not supported for the red and blue wires, only for "
                    "the black wire",
                    path=[i, CONF_FREQUENCY],
                )

    return base_validated


def _inject_variant_defaults(config):
    if not isinstance(config, dict):
        return config
    config = dict(config)
    variant = str(config.get(CONF_VARIANT, "vue2")).lower()
    if CONF_RESET_PIN not in config:
        if variant == "vue3":
            config[CONF_RESET_PIN] = "GPIO23"
    elif (
        config[CONF_RESET_PIN] in (None, False)
        or str(config[CONF_RESET_PIN]).lower() == "none"
    ):
        config.pop(CONF_RESET_PIN, None)
    return config


def _apply_phase_defaults(config):
    variant = config.get(CONF_VARIANT, "vue2")
    default_cal = (
        VUE3_DEFAULT_CALIBRATION if variant == "vue3" else VUE2_DEFAULT_CALIBRATION
    )
    for phase in config[CONF_PHASES]:
        if CONF_CALIBRATION not in phase:
            phase[CONF_CALIBRATION] = default_cal
    return config


CONFIG_SCHEMA = cv.All(
    _inject_variant_defaults,
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(EmporiaVueComponent),
            cv.Required(CONF_PHASES): validate_phases,
            cv.Required(CONF_CT_CLAMPS): cv.ensure_list(SCHEMA_CT_CLAMP),
            cv.Optional(CONF_VARIANT, default="vue2"): cv.one_of(
                "vue2", "vue3", lower=True
            ),
            cv.Optional(CONF_RESET_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_UDP_STREAM_PORT): cv.port,
            cv.Optional(CONF_ON_UPDATE): automation.validate_automation(
                {
                    cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(
                        EmporiaVueUpdateTrigger
                    ),
                }
            ),
        },
    )
    .extend(cv.polling_component_schema("200ms"))
    .extend(i2c.i2c_device_schema(0x64)),
    cv.only_on_esp32,
    _apply_phase_defaults,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)

    if config.get(CONF_VARIANT, "vue2") == "vue3":
        cg.add_define("EMPORIA_VUE_VARIANT_VUE3")
    else:
        cg.add_define("EMPORIA_VUE_VARIANT_VUE2")

    if CONF_RESET_PIN in config:
        reset_pin = await cg.gpio_pin_expression(config[CONF_RESET_PIN])
        cg.add(var.set_reset_pin(reset_pin))

    if CONF_UDP_STREAM_PORT in config:
        cg.add(var.set_udp_stream_port(config[CONF_UDP_STREAM_PORT]))

    phases = []
    for phase_config in config[CONF_PHASES]:
        phase_var = cg.new_Pvariable(phase_config[CONF_ID], PhaseConfig())
        cg.add(phase_var.set_input_wire(phase_config[CONF_INPUT]))
        cg.add(
            phase_var.set_calibration(
                cg.RawExpression(f"{phase_config[CONF_CALIBRATION]!r}")
            )
        )

        if CONF_VOLTAGE in phase_config:
            voltage_sensor = await sensor.new_sensor(phase_config[CONF_VOLTAGE])
            cg.add(phase_var.set_voltage_sensor(voltage_sensor))

        if CONF_FREQUENCY in phase_config:
            frequency_sensor = await sensor.new_sensor(phase_config[CONF_FREQUENCY])
            cg.add(phase_var.set_frequency_sensor(frequency_sensor))

        if CONF_PHASE_ANGLE in phase_config:
            phase_angle_sensor = await sensor.new_sensor(phase_config[CONF_PHASE_ANGLE])
            cg.add(phase_var.set_phase_angle_sensor(phase_angle_sensor))

        phases.append(phase_var)
    cg.add(var.set_phases(phases))

    ct_clamps = []
    for ct_config in config[CONF_CT_CLAMPS]:
        ct_clamp_var = cg.new_Pvariable(ct_config[CONF_ID], CTClampConfig())
        phase_var = await cg.get_variable(ct_config[CONF_PHASE_ID])
        cg.add(ct_clamp_var.set_phase(phase_var))
        cg.add(ct_clamp_var.set_input_port(ct_config[CONF_INPUT]))
        cg.add(
            ct_clamp_var.set_calibration(
                cg.RawExpression(f"{ct_config[CONF_CALIBRATION]!r}")
            )
        )

        if CONF_POWER in ct_config:
            power_sensor = await sensor.new_sensor(ct_config[CONF_POWER])
            cg.add(ct_clamp_var.set_power_sensor(power_sensor))

        if CONF_CURRENT in ct_config:
            current_sensor = await sensor.new_sensor(ct_config[CONF_CURRENT])
            cg.add(ct_clamp_var.set_current_sensor(current_sensor))

        ct_clamps.append(ct_clamp_var)
    cg.add(var.set_ct_clamps(ct_clamps))

    for trigger_conf in config.get(CONF_ON_UPDATE, []):
        trigger = cg.new_Pvariable(trigger_conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], trigger_conf)
