# drone-delivery

Pitched to me by my cousin. I was inspired by watching Amazon drone deliveries (which were kinda dreadful to watch drop packages in the wrong place) and thought B2B drone delivery might be the next big thing if it was streamlined. Could still be with the right idea.

The fleet runs in a Rust discrete event sim on real Pittsburgh map, terrain, and weather data, with individual flights in PX4, Gazebo, and ROS 2.

- In good weather a 900 watt hour multirotor gets deliveries done about 4.2x faster than a truck (around 463 seconds door to door)
- A 16 kilogram VTOL with a 620 watt hour battery reaches 14.7 kilometers with a 5 kilogram pod, cutting an 11.1 kilometer river crossing from 41.3 minutes by truck to 18.2 minutes
- Cold weather wrecks battery range and an 8 meters per second crosswind pushed landings outside the latch radius

Ran into a few issues here and there too, like the drone hovering 5 meters off the pad after a 2 kilometer flight because Gazebo GPS and PX4 disagreed on Earth shape.

![VTOL in transition over Pittsburgh](docs/media/hero_transition.png)
