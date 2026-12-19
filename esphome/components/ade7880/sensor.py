from esphome import automation, core, pins
import esphome.codegen as cg
from esphome.components import binary_sensor, i2c, sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_ACTIVE_POWER,
    CONF_APPARENT_POWER,
    CONF_CALIBRATION,
    CONF_CURRENT,
    CONF_FORWARD_ACTIVE_ENERGY,
    CONF_FREQUENCY,
    CONF_ID,
    CONF_NAME,
    CONF_PHASE_A,
    CONF_PHASE_ANGLE,
    CONF_PHASE_B,
    CONF_PHASE_C,
    CONF_POWER_FACTOR,
    CONF_RESET_PIN,
    CONF_REVERSE_ACTIVE_ENERGY,
    CONF_VOLTAGE,
    CONF_VOLTAGE_GAIN,
    DEVICE_CLASS_POWER_FACTOR,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_DEGREES,
    UNIT_PERCENT,
    UNIT_VOLT_AMPS_HOURS,
    UNIT_VOLT_AMPS_REACTIVE_HOURS,
)
from esphome.cpp_generator import MockObj
from esphome.types import ConfigType

DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["binary_sensor"]

ade7880_ns = cg.esphome_ns.namespace("ade7880")
ADE7880 = ade7880_ns.class_("ADE7880", cg.PollingComponent, i2c.I2CDevice)
NeutralChannel = ade7880_ns.struct("NeutralChannel")
PowerChannel = ade7880_ns.struct("PowerChannel")
TotalChannel = ade7880_ns.struct("TotalChannel")

CONF_CURRENT_GAIN = "current_gain"
CONF_IRQ0_PIN = "irq0_pin"
CONF_IRQ1_PIN = "irq1_pin"
CONF_POWER_GAIN = "power_gain"

CONF_NEUTRAL = "neutral"
CONF_CURRENT_PGA = "current_pga"
CONF_NEUTRAL_PGA = "neutral_pga"
CONF_VOLTAGE_PGA = "voltage_pga"

# Gain 1, 2 or 4 gives the GAIN register field value 0, 1 or 2
PGA_GAINS = {1: 0, 2: 1, 4: 2}
CONF_HARMONICS = "harmonics"
CONF_ENERGY_UPDATE_INTERVAL = "energy_update_interval"
CONF_TOTAL = "total"
CONF_ACTIVE_ENERGY = "active_energy"
CONF_ORDER = "order"
CONF_ENABLED = "enabled"
CONF_SAG = "sag"
CONF_OVERVOLTAGE = "overvoltage"
CONF_EXPORTING = "exporting"
CONF_PHASE_LOSS = "phase_loss"
CONF_PHASE_LOSS_TIMEOUT = "phase_loss_timeout"
CONF_PHASE_SEQUENCE_ERROR = "phase_sequence_error"
CONF_SAG_VOLTAGE = "sag_voltage"
CONF_SAG_CYCLES = "sag_cycles"
CONF_OVERVOLTAGE_THRESHOLD = "overvoltage_threshold"
POWER_BINARY_TYPES = (CONF_SAG, CONF_OVERVOLTAGE, CONF_EXPORTING, CONF_PHASE_LOSS)
CONF_PHASE = "phase"
CONF_FUNDAMENTAL_VOLTAGE = "fundamental_voltage"
CONF_FUNDAMENTAL_CURRENT = "fundamental_current"
CONF_FUNDAMENTAL_ACTIVE_POWER = "fundamental_active_power"
CONF_FUNDAMENTAL_REACTIVE_POWER = "fundamental_reactive_power"
CONF_FUNDAMENTAL_APPARENT_POWER = "fundamental_apparent_power"
CONF_VOLTAGE_THD = "voltage_thd"
CONF_CURRENT_THD = "current_thd"
CONF_VOLTAGE_RMS = "voltage_rms"
CONF_CURRENT_RMS = "current_rms"
CONF_VOLTAGE_DISTORTION = "voltage_distortion"
CONF_CURRENT_DISTORTION = "current_distortion"

Harmonic = ade7880_ns.struct("Harmonic")
HarmonicsChannel = ade7880_ns.struct("HarmonicsChannel")

# Value written to HCONFIG HPHASE
HARMONIC_PHASES = {"phase_a": 0, "phase_b": 1, "phase_c": 2, "neutral": 3}
# Only the harmonic rms and distortion registers are updated while the neutral is analyzed
HARMONICS_PHASE_ONLY = (
    CONF_FUNDAMENTAL_VOLTAGE,
    CONF_FUNDAMENTAL_CURRENT,
    CONF_FUNDAMENTAL_ACTIVE_POWER,
    CONF_FUNDAMENTAL_REACTIVE_POWER,
    CONF_FUNDAMENTAL_APPARENT_POWER,
    CONF_VOLTAGE_THD,
    CONF_CURRENT_THD,
)
HARMONIC_SENSOR_TYPES = (
    CONF_VOLTAGE_RMS,
    CONF_CURRENT_RMS,
    CONF_VOLTAGE_DISTORTION,
    CONF_CURRENT_DISTORTION,
)
CONF_VOLTAGE_CURRENT_ANGLE = "voltage_current_angle"
CONF_APPARENT_ENERGY = "apparent_energy"
CONF_REACTIVE_ENERGY = "reactive_energy"

# Tuple of sensor types that can be configured for power channels
POWER_SENSOR_TYPES = (
    CONF_CURRENT,
    CONF_VOLTAGE,
    CONF_ACTIVE_POWER,
    CONF_APPARENT_POWER,
    CONF_POWER_FACTOR,
    CONF_FORWARD_ACTIVE_ENERGY,
    CONF_REVERSE_ACTIVE_ENERGY,
    CONF_FREQUENCY,
    CONF_VOLTAGE_CURRENT_ANGLE,
    CONF_APPARENT_ENERGY,
    CONF_REACTIVE_ENERGY,
)
TOTAL_SENSOR_TYPES = (
    CONF_ACTIVE_POWER,
    CONF_APPARENT_POWER,
    CONF_ACTIVE_ENERGY,
    CONF_FORWARD_ACTIVE_ENERGY,
    CONF_REVERSE_ACTIVE_ENERGY,
    CONF_APPARENT_ENERGY,
    CONF_REACTIVE_ENERGY,
)
POWER_CALIBRATION_TYPES = (
    CONF_CURRENT_GAIN,
    CONF_VOLTAGE_GAIN,
    CONF_POWER_GAIN,
    CONF_PHASE_ANGLE,
)

# Channel config key, ADE7880 setter, sensor types, calibration types
CHANNELS = (
    (CONF_PHASE_A, "set_channel_a", POWER_SENSOR_TYPES, POWER_CALIBRATION_TYPES),
    (CONF_PHASE_B, "set_channel_b", POWER_SENSOR_TYPES, POWER_CALIBRATION_TYPES),
    (CONF_PHASE_C, "set_channel_c", POWER_SENSOR_TYPES, POWER_CALIBRATION_TYPES),
    (CONF_NEUTRAL, "set_channel_n", (CONF_CURRENT,), (CONF_CURRENT_GAIN,)),
)

TOTAL_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(TotalChannel),
        cv.Optional(CONF_ACTIVE_POWER): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.POWER, accuracy_decimals=1),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_APPARENT_POWER): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.APPARENT_POWER, accuracy_decimals=1),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_ACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                kind=sensor.ENERGY_WH,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_FORWARD_ACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                kind=sensor.ENERGY_WH,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_REVERSE_ACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                kind=sensor.ENERGY_WH,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_APPARENT_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_VOLT_AMPS_HOURS,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_REACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_VOLT_AMPS_REACTIVE_HOURS,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL,
            ),
            key=CONF_NAME,
        ),
    }
)

NEUTRAL_CHANNEL_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(NeutralChannel),
        cv.Optional(CONF_NAME): cv.string_strict,
        cv.Required(CONF_CURRENT): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.CURRENT, accuracy_decimals=2),
            key=CONF_NAME,
        ),
        cv.Required(CONF_CALIBRATION): cv.Schema(
            {
                cv.Required(CONF_CURRENT_GAIN): cv.int_,
            },
        ),
    }
)

POWER_CHANNEL_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(PowerChannel),
        cv.Optional(CONF_NAME): cv.string_strict,
        cv.Optional(CONF_VOLTAGE): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.VOLTAGE, accuracy_decimals=1),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_CURRENT): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.CURRENT, accuracy_decimals=2),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_ACTIVE_POWER): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.POWER, accuracy_decimals=1),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_APPARENT_POWER): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.APPARENT_POWER, accuracy_decimals=1),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_POWER_FACTOR): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_POWER_FACTOR,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_FORWARD_ACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.ENERGY_WH, accuracy_decimals=2),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_REVERSE_ACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                kind=sensor.ENERGY_WH,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_FREQUENCY): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.FREQUENCY, accuracy_decimals=2),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_VOLTAGE_CURRENT_ANGLE): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_DEGREES,
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_APPARENT_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_VOLT_AMPS_HOURS,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_REACTIVE_ENERGY): cv.maybe_simple_value(
            sensor.sensor_schema(
                unit_of_measurement=UNIT_VOLT_AMPS_REACTIVE_HOURS,
                accuracy_decimals=2,
                state_class=STATE_CLASS_TOTAL,
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_SAG): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_OVERVOLTAGE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_EXPORTING): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_PHASE_LOSS): binary_sensor.binary_sensor_schema(),
        cv.Required(CONF_CALIBRATION): cv.Schema(
            {
                cv.Required(CONF_CURRENT_GAIN): cv.int_,
                cv.Required(CONF_VOLTAGE_GAIN): cv.int_,
                cv.Required(CONF_POWER_GAIN): cv.int_,
                cv.Required(CONF_PHASE_ANGLE): cv.int_,
            },
        ),
    }
)


def _percent_sensor() -> cv.Schema:
    return cv.maybe_simple_value(
        sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        key=CONF_NAME,
    )


HARMONIC_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(Harmonic),
        cv.Required(CONF_ORDER): cv.int_range(min=2, max=63),
        cv.Optional(CONF_VOLTAGE_RMS): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.VOLTAGE, accuracy_decimals=2),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_CURRENT_RMS): cv.maybe_simple_value(
            sensor.sensor_schema(kind=sensor.CURRENT, accuracy_decimals=3),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_VOLTAGE_DISTORTION): _percent_sensor(),
        cv.Optional(CONF_CURRENT_DISTORTION): _percent_sensor(),
    }
)


def validate_harmonics(config: ConfigType) -> ConfigType:
    """Check the sensors against what the analyzed phase provides."""
    if config[CONF_PHASE] == "neutral":
        for key in HARMONICS_PHASE_ONLY:
            if key in config:
                raise cv.Invalid(
                    f"'{key}' is not available while the neutral is analyzed"
                )
        # The voltage registers hold the sum of the phase currents (ISUM) in this mode
        for harmonic in config.get(CONF_HARMONICS, []):
            for key in (CONF_VOLTAGE_RMS, CONF_VOLTAGE_DISTORTION):
                if key in harmonic:
                    raise cv.Invalid(
                        f"'{key}' is not available while the neutral is analyzed"
                    )
    orders = [harmonic[CONF_ORDER] for harmonic in config.get(CONF_HARMONICS, [])]
    if len(orders) != len(set(orders)):
        raise cv.Invalid("Each harmonic order can only be listed once")
    return config


HARMONICS_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HarmonicsChannel),
            cv.Required(CONF_PHASE): cv.one_of(*HARMONIC_PHASES, lower=True),
            cv.Optional(CONF_ENABLED, default=True): cv.boolean,
            cv.Optional(CONF_FUNDAMENTAL_VOLTAGE): cv.maybe_simple_value(
                sensor.sensor_schema(kind=sensor.VOLTAGE, accuracy_decimals=2),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_FUNDAMENTAL_CURRENT): cv.maybe_simple_value(
                sensor.sensor_schema(kind=sensor.CURRENT, accuracy_decimals=3),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_FUNDAMENTAL_ACTIVE_POWER): cv.maybe_simple_value(
                sensor.sensor_schema(kind=sensor.POWER, accuracy_decimals=1),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_FUNDAMENTAL_REACTIVE_POWER): cv.maybe_simple_value(
                sensor.sensor_schema(kind=sensor.REACTIVE_POWER, accuracy_decimals=1),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_FUNDAMENTAL_APPARENT_POWER): cv.maybe_simple_value(
                sensor.sensor_schema(kind=sensor.APPARENT_POWER, accuracy_decimals=1),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_VOLTAGE_THD): _percent_sensor(),
            cv.Optional(CONF_CURRENT_THD): _percent_sensor(),
            cv.Optional(CONF_HARMONICS): cv.All(
                cv.ensure_list(HARMONIC_SCHEMA), cv.Length(max=3)
            ),
        }
    ),
    validate_harmonics,
)


def prefix_sensor_name(
    sensor_conf: ConfigType,
    channel_name: str,
    channel_config: ConfigType,
    sensor_type: str,
) -> None:
    """Helper to prefix sensor name with channel name.

    Args:
        sensor_conf: The sensor configuration (dict or string)
        channel_name: The channel name to prefix with
        channel_config: The channel configuration to update
        sensor_type: The sensor type key in the channel config
    """
    if isinstance(sensor_conf, dict) and CONF_NAME in sensor_conf:
        sensor_name = sensor_conf[CONF_NAME]
        if sensor_name and not sensor_name.startswith(channel_name):
            sensor_conf[CONF_NAME] = f"{channel_name} {sensor_name}"
    elif isinstance(sensor_conf, str):
        # Simple value case - convert to dict with prefixed name
        channel_config[sensor_type] = {CONF_NAME: f"{channel_name} {sensor_conf}"}


def process_channel_sensors(
    config: ConfigType, channel_key: str, sensor_types: tuple[str, ...]
) -> None:
    """Process sensors for a channel and prefix their names.

    Args:
        config: The main configuration
        channel_key: The channel key (e.g., CONF_PHASE_A, CONF_NEUTRAL)
        sensor_types: Tuple of sensor types to process for this channel
    """
    if not (channel_config := config.get(channel_key)) or not (
        channel_name := channel_config.get(CONF_NAME)
    ):
        return

    for sensor_type in sensor_types:
        if sensor_conf := channel_config.get(sensor_type):
            prefix_sensor_name(sensor_conf, channel_name, channel_config, sensor_type)


def validate_alerts(config: ConfigType) -> ConfigType:
    """Check that the sag and overvoltage sensors have a level to work with."""
    phases = (CONF_PHASE_A, CONF_PHASE_B, CONF_PHASE_C)
    for sensor_key, level_key in (
        (CONF_SAG, CONF_SAG_VOLTAGE),
        (CONF_OVERVOLTAGE, CONF_OVERVOLTAGE_THRESHOLD),
    ):
        if level_key not in config and any(
            sensor_key in config.get(phase, {}) for phase in phases
        ):
            raise cv.Invalid(f"'{sensor_key}' needs '{level_key}' to be set")
    return config


def preprocess_channels(config: ConfigType) -> ConfigType:
    """Preprocess channel configurations to add channel name prefix to sensor names."""
    for channel_key, _, sensor_types, _ in CHANNELS:
        if channel_key != CONF_NEUTRAL:
            sensor_types = (*sensor_types, *POWER_BINARY_TYPES)
        process_channel_sensors(config, channel_key, sensor_types)

    return config


CONFIG_SCHEMA = cv.All(
    preprocess_channels,
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ADE7880),
            cv.Optional(CONF_FREQUENCY, default="50Hz"): cv.All(
                cv.frequency, cv.float_range(min=45.0, max=66.0)
            ),
            cv.Optional(CONF_CURRENT_PGA, default=1): cv.one_of(*PGA_GAINS, int=True),
            cv.Optional(CONF_NEUTRAL_PGA, default=1): cv.one_of(*PGA_GAINS, int=True),
            cv.Optional(CONF_VOLTAGE_PGA, default=1): cv.one_of(*PGA_GAINS, int=True),
            cv.Optional(CONF_ENERGY_UPDATE_INTERVAL): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=core.TimePeriod(milliseconds=250)),
            ),
            cv.Optional(CONF_SAG_VOLTAGE): cv.All(
                cv.voltage, cv.Range(min=1.0, max=500.0)
            ),
            cv.Optional(CONF_SAG_CYCLES, default=4): cv.int_range(min=1, max=255),
            cv.Optional(CONF_PHASE_LOSS_TIMEOUT, default="200ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(
                    min=core.TimePeriod(milliseconds=20),
                    max=core.TimePeriod(milliseconds=4000),
                ),
            ),
            cv.Optional(CONF_PHASE_SEQUENCE_ERROR): cv.maybe_simple_value(
                binary_sensor.binary_sensor_schema(), key=CONF_NAME
            ),
            cv.Optional(CONF_OVERVOLTAGE_THRESHOLD): cv.All(
                cv.voltage, cv.Range(min=1.0, max=500.0)
            ),
            cv.Optional(CONF_IRQ0_PIN): pins.internal_gpio_input_pin_schema,
            cv.Required(CONF_IRQ1_PIN): pins.internal_gpio_input_pin_schema,
            cv.Optional(CONF_RESET_PIN): pins.internal_gpio_output_pin_schema,
            cv.Optional(CONF_PHASE_A): POWER_CHANNEL_SCHEMA,
            cv.Optional(CONF_PHASE_B): POWER_CHANNEL_SCHEMA,
            cv.Optional(CONF_PHASE_C): POWER_CHANNEL_SCHEMA,
            cv.Optional(CONF_NEUTRAL): NEUTRAL_CHANNEL_SCHEMA,
            cv.Optional(CONF_HARMONICS): HARMONICS_SCHEMA,
            cv.Optional(CONF_TOTAL): TOTAL_SCHEMA,
        }
    )
    .extend(cv.polling_component_schema("60s"))
    .extend(i2c.i2c_device_schema(0x38)),
    validate_alerts,
)


async def new_channel(
    config: ConfigType,
    sensor_types: tuple[str, ...],
    calibration_types: tuple[str, ...],
) -> MockObj:
    var = cg.new_Pvariable(config[CONF_ID])

    sensors = sensor.sub_sensors(config)
    for sensor_type in sensor_types:
        await sensors(sensor_type, getattr(var, f"set_{sensor_type}"))

    for binary_type in POWER_BINARY_TYPES:
        if binary_conf := config.get(binary_type):
            binary = await binary_sensor.new_binary_sensor(binary_conf)
            cg.add(getattr(var, f"set_{binary_type}")(binary))

    calibration = config[CONF_CALIBRATION]
    for calib_type in calibration_types:
        cg.add(getattr(var, f"set_{calib_type}_calibration")(calibration[calib_type]))

    return var


async def to_code(config: ConfigType) -> None:
    var = await i2c.new_i2c_component(config)

    await cg.add_pin(var.set_irq0_pin, config.get(CONF_IRQ0_PIN))
    await cg.add_pin(var.set_irq1_pin, config[CONF_IRQ1_PIN])
    await cg.add_pin(var.set_reset_pin, config.get(CONF_RESET_PIN))

    cg.add(var.set_frequency(config[CONF_FREQUENCY]))
    if CONF_SAG_VOLTAGE in config:
        cg.add(var.set_sag(config[CONF_SAG_VOLTAGE], config[CONF_SAG_CYCLES]))
    # The timeout register counts in steps of 62.5 microseconds
    cg.add(
        var.set_phase_loss_timeout(
            int(config[CONF_PHASE_LOSS_TIMEOUT].total_milliseconds * 16)
        )
    )
    if sequence_conf := config.get(CONF_PHASE_SEQUENCE_ERROR):
        sequence = await binary_sensor.new_binary_sensor(sequence_conf)
        cg.add(var.set_phase_sequence_error(sequence))
    cg.add_optional(
        var.set_overvoltage_threshold, config.get(CONF_OVERVOLTAGE_THRESHOLD)
    )
    cg.add_optional(
        var.set_energy_update_interval, config.get(CONF_ENERGY_UPDATE_INTERVAL)
    )
    cg.add(
        var.set_gains(
            PGA_GAINS[config[CONF_CURRENT_PGA]],
            PGA_GAINS[config[CONF_NEUTRAL_PGA]],
            PGA_GAINS[config[CONF_VOLTAGE_PGA]],
        )
    )

    for channel_key, setter, sensor_types, calibration_types in CHANNELS:
        if channel := config.get(channel_key):
            chan = await new_channel(channel, sensor_types, calibration_types)
            cg.add(getattr(var, setter)(chan))

    if total := config.get(CONF_TOTAL):
        chan = cg.new_Pvariable(total[CONF_ID])
        sensors = sensor.sub_sensors(total)
        for sensor_type in TOTAL_SENSOR_TYPES:
            await sensors(sensor_type, getattr(chan, f"set_{sensor_type}"))
        cg.add(var.set_total(chan))

    if harmonics := config.get(CONF_HARMONICS):
        chan = cg.new_Pvariable(harmonics[CONF_ID])
        cg.add(chan.set_phase(HARMONIC_PHASES[harmonics[CONF_PHASE]]))
        cg.add(chan.set_enabled(harmonics[CONF_ENABLED]))
        sensors = sensor.sub_sensors(harmonics)
        for sensor_type in HARMONICS_PHASE_ONLY:
            await sensors(sensor_type, getattr(chan, f"set_{sensor_type}"))
        for index, harmonic_conf in enumerate(harmonics.get(CONF_HARMONICS, [])):
            harmonic = cg.new_Pvariable(harmonic_conf[CONF_ID])
            cg.add(harmonic.set_order(harmonic_conf[CONF_ORDER]))
            harmonic_sensors = sensor.sub_sensors(harmonic_conf)
            for sensor_type in HARMONIC_SENSOR_TYPES:
                await harmonic_sensors(
                    sensor_type, getattr(harmonic, f"set_{sensor_type}")
                )
            cg.add(chan.set_harmonic(index, harmonic))
        cg.add(var.set_harmonics(chan))


GAIN_VALUE = cv.templatable(cv.one_of(*PGA_GAINS, int=True))
ORDER_VALUE = cv.templatable(cv.int_range(min=2, max=63))
CONF_ORDERS = ("order_1", "order_2", "order_3")

automation.register_apply_action(
    "ade7880.set_gains",
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(ADE7880),
            cv.Optional(CONF_CURRENT_PGA): GAIN_VALUE,
            cv.Optional(CONF_NEUTRAL_PGA): GAIN_VALUE,
            cv.Optional(CONF_VOLTAGE_PGA): GAIN_VALUE,
        }
    ),
    automation.ApplyField(CONF_CURRENT_PGA, "set_gain(0, {})", cg.uint8),
    automation.ApplyField(CONF_NEUTRAL_PGA, "set_gain(1, {})", cg.uint8),
    automation.ApplyField(CONF_VOLTAGE_PGA, "set_gain(2, {})", cg.uint8),
    automation.ApplyCall("apply_settings()"),
)

automation.register_apply_action(
    "ade7880.set_harmonics",
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(ADE7880),
            cv.Optional(CONF_ENABLED): cv.templatable(cv.boolean),
            cv.Optional(CONF_PHASE): cv.templatable(
                cv.enum(HARMONIC_PHASES, lower=True)
            ),
            cv.Optional(CONF_ORDERS[0]): ORDER_VALUE,
            cv.Optional(CONF_ORDERS[1]): ORDER_VALUE,
            cv.Optional(CONF_ORDERS[2]): ORDER_VALUE,
        }
    ),
    automation.ApplyField(CONF_ENABLED, "set_harmonics_enabled({})", cg.bool_),
    automation.ApplyField(CONF_PHASE, "set_harmonics_phase({})", cg.uint8),
    automation.ApplyField(CONF_ORDERS[0], "set_harmonic_order(0, {})", cg.uint8),
    automation.ApplyField(CONF_ORDERS[1], "set_harmonic_order(1, {})", cg.uint8),
    automation.ApplyField(CONF_ORDERS[2], "set_harmonic_order(2, {})", cg.uint8),
    automation.ApplyCall("apply_settings()"),
)
