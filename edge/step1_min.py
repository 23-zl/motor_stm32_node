import paho.mqtt.client as mqtt

HOST, PORT = "YOUR_BROKER_IP", 1883
USER, PWD = "node", "node"


def on_connect(client, userdata, flags, reason_code, properties):
    print("connected, rc =", reason_code)
    if reason_code == 0:
        client.subscribe("motor/#", qos=0)
        print("subscribed motor/#")


def on_message(client, userdata, msg):
    print(msg.topic, msg.payload.decode("utf-8", errors="replace")[:120])


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="edge_step1")
c.username_pw_set(USER, PWD)
c.on_connect = on_connect
c.on_message = on_message
c.connect(HOST, PORT, 30)
c.loop_forever()