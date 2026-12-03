"""dirtlathe runtime: the site controller over MQTT, and a simulated site to test it against.

`dirtlathe run` is the controller a real site would use. `dirtlathe simulate-site` starts a
world, a lidar probe and one process per machine that speak dirtlathe Wire over MQTT,
so the controller can be tested end to end exactly as it would talk to hardware.
Needs paho-mqtt (`pip install paho-mqtt`) and an MQTT broker such as Mosquitto.
"""
