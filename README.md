# Mini Camera's v2

## Summary

This project was inspired by my mother, and having acquired a set of home camera's
from a reputable brand. I had recently work displaying frame data and publishing RTSP
streams, so I looked at this as a fun side project. My goal was to reproduce a camera
by sourcing the hardware and designing and 3D printing an enclosure. The first version
of these camera's can be seen below

<!-- TODO: put up images of current cameras -->

These cameras use a RaspberryPi zero, and an arducam 0v5647. PiOS has an rpicam cli
that is easy to use to stream rtsp to a MediaMTX server running on my homelab.

There were a lot of constraints that I will list here:

<!-- TODO: list problems, constraints, bottlenecks -->

The direction we are moving to, is building our own board, and writing the
firmware ourselves. So a little closer to my relevant experience from a work project.
We are targeting the esp32p4 board, and will use a two chip setup with the esp32c6 for
wifi capabilities for my homelab.
