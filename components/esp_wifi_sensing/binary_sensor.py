import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import CONF_ID, DEVICE_CLASS_MOTION

from . import CONF_ESP_WIFI_SENSING_ID, ESP_WIFI_SENSING_COMPONENT_SCHEMA

CONF_MOTION = "motion"
CONF_MOTION_3 = "motion_3"
CONF_MOTION_MVS2 = "motion_mvs2"
CONF_MOTION_MVS3 = "motion_mvs3"
CONF_TOP3 = "top3"

DEPENDENCIES = ["esp_wifi_sensing"]

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(CONF_ID): cv.declare_id(cg.EntityBase),
            cv.Optional(CONF_MOTION): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_MOTION,
            ),
            cv.Optional(CONF_MOTION_3): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_MOTION,
            ),
            cv.Optional(CONF_MOTION_MVS2): binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_MOTION),
            cv.Optional(CONF_MOTION_MVS3): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_MOTION,
            ),
            cv.Optional(CONF_TOP3): binary_sensor.binary_sensor_schema(),
        }
    ).extend(ESP_WIFI_SENSING_COMPONENT_SCHEMA),
    cv.has_at_least_one_key(CONF_MOTION, CONF_MOTION_3, CONF_TOP3),
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_ESP_WIFI_SENSING_ID])

    if CONF_MOTION in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_MOTION])
        cg.add(parent.set_motion_binary_sensor(sens))

    if CONF_MOTION_3 in config:
        sens_3 = await binary_sensor.new_binary_sensor(config[CONF_MOTION_3])
        cg.add(parent.set_motion_3_binary_sensor(sens_3))

    if CONF_MOTION_MVS2 in config:
        sens_mvs2 = await binary_sensor.new_binary_sensor(config[CONF_MOTION_MVS2])
        cg.add(parent.set_motion_mvs2_binary_sensor(sens_mvs2))

    if CONF_MOTION_MVS3 in config:
        sens_mvs3 = await binary_sensor.new_binary_sensor(config[CONF_MOTION_MVS3])
        cg.add(parent.set_motion_mvs3_binary_sensor(sens_mvs3))

    if CONF_TOP3 in config:
        top3 = await binary_sensor.new_binary_sensor(config[CONF_TOP3])
        cg.add(parent.set_top3_binary_sensor(top3))
