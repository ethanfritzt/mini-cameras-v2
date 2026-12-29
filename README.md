# Mini Camera's v2

## Summary

This project was inspired by my mother, and having acquired a set of home camera's
from a reputable brand. I had recently work displaying frame data and publishing RTSP
streams, so I looked at this as a fun side project. My goal was to reproduce a camera
by sourcing the hardware and designing and 3D printing an enclosure. The first version
of these camera's can be seen below

![Front of the first 3D-printed camera enclosure](docs/cameras/v1-front.jpg)

![Opened enclosure showing the Arducam OV5647 module](docs/cameras/v1-lens.jpg)

![Raspberry Pi Zero inside the enclosure, powered over USB](docs/cameras/v1-internals.jpg)

These cameras use a RaspberryPi zero, and an arducam 0v5647. PiOS has an rpicam cli
that is easy to use to stream rtsp to a MediaMTX server running on my homelab.

There were a lot of constraints that I will list here:

1. Pi zero's kept crashing after about an hour or two of being up

Temporary solution: heatskinks.

I tried to lighten the load of the pi, and looking back im sure there was a lighter OS i could have ran
or I could have removed a lot of services I didn't need and come away with a bare bones piOS. The heat sinks
worked fine instead, and the camera's have been running close to a year without failure (not verifiable, currently there is no way to view uptime of the cameras).

2. Resolution capped at 600x400

Because of the terrible performance I was getting (which is most likely my fault and not the pi), resolution was maxed out at 600x400
else the cameras would just crash and be unrecoverable until a reboot.

3. Size limitations

I was limited by the baord size of the pi and my enclosure represents that. I am sure I could have created a more
creative and complciated design to make it more compact, but no way is a pi zero fitting in a production line camera encolsure.

The direction we are moving to, is building our own board, and writing the
firmware ourselves. So a little closer to my relevant experience from a work project.
We are targeting the esp32p4 board, and will use a two chip setup with the esp32c6 for
wifi capabilities for my homelab.
