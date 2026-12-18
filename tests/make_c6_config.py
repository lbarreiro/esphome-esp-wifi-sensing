"""Generate a build-only XIAO ESP32-C6 config from the actual user package."""
from pathlib import Path
import re

package = Path("esphome/esp-sensing.yaml").read_text()
package, changed = re.subn(
    r"(?ms)^external_components:\n.*?(?=^esp_wifi_sensing:)",
    "external_components:\n  - source:\n      type: local\n      path: ../components\n"
    "    components: [esp_wifi_sensing]\n\n",
    package,
)
assert changed == 1
package = package.replace("  variant: ESP32C6", "  board: seeed_xiao_esp32c6\n  variant: ESP32C6", 1)
prefix = """substitutions:
  name: esp-sensing-ci
  friendly_name: ESP Sensing CI
  mvs_threshold: "8.1"

wifi:
  ssid: build-only
  password: build-only-password

api:

ota:
  - platform: esphome

"""
Path("examples/esp_sensing_ci.yaml").write_text(prefix + package)
