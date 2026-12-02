# drone-delivery

I thought delivery drones would be the future but honestly quite disappointing results, unless you are Amazon and have infinite resources at your disposal.

A simulation of a B2B drone delivery network built on real Pittsburgh map, terrain, and weather data, compared against a truck baseline.

The network and fleet logic run in a Rust discrete-event simulator, a Python pipeline builds the routes from OpenStreetMap and elevation data, and individual quadrotor/VTOL flights run in PX4 SITL, Gazebo, and ROS 2.

![VTOL in transition over Pittsburgh](docs/media/hero_transition.png)
