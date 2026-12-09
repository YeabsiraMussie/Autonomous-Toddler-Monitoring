# Phase 9A.3 animated toddler

The optional `toddler_model:=animated` mode runs inside the existing furnished
visual demonstration. The default is still `simple`. The launch enables the
actor only for `mode:=visual` with `toddler:=true`. The existing supervisor
continues to clear all enabled authorization sources in that mode. The
actor publishes animation frames and state only. The isolated manual mode
continues to run without any toddler.

## Asset and Gazebo version

The baked skin is a clothed, textured, 0.9005 m fictional toddler with 18
bones. See [asset credits](ASSET_LICENSES.md). Using Blender would add a large
installation and still require a Classic-compatible export. The source GLB
had its rest pose baked and contained no weights to retarget. The Python
converter therefore fits a local rig, weights the skin and authors poses
directly. A BVH workflow would require a matching hierarchy and retargeting
of translations to this child's limb lengths. No stock adult or motion-capture
clips were used. Gazebo 9's native Actor handles skeletal interpolation and
rendering with a small C++ system plugin supplying script time and actor pose.
[Classic actor guide](https://classic.gazebosim.org/tutorials?tut=actor) · [Gazebo 9.0.0 Actor source](https://github.com/gazebosim/gazebo/blob/gazebo9_9.0.0/gazebo/physics/Actor.cc)

The installed 9.0.0 loader loops while reading nested animation containers.
Its triangle path can also index skin weights incorrectly. The converter
uses one flat COLLADA animation timeline and triangular polylists. The
factory-spawn path initializes the actor without loading the actor's own
model plugins, so the existing Gazebo server loads the driver explicitly
only for the animated launch. The driver disables the actor's generated
joint-proxy collision masks after binding.

## Behaviour and clearance

The controller uses simulation time and seeded selection on the six existing
edges connecting five central-floor waypoints. Each edge has a baked clip
whose duration comes from its length and the configured nominal 0.34 m/s
speed. The character eases into and out of each edge. The foot solver places
alternating support feet in fixed positions while the actor advances. Hips
settle during walking, knees use a two-link IK solve, and the upper body
counter-swings. The actor root track has no horizontal motion. Script time
and actor translation use the same progress equation. Shoes use the source
mesh's lowest sole as the zero-height reference.

States are standing idle with a small head turn, walking, turning,
sitting down, sitting idle and standing up. Each moving clip begins
and ends in the same neutral pose used by the adjacent clips. Turning
uses pre-baked stepping clips at 15-degree increments, with an exact
world heading at the endpoint. Small heading corrections below 7.5°
are applied when walking starts. The sit and rise clips are authored
procedurally. They move the hips vertically and shift the feet to get a
recognizable folded-leg floor pose. No object interaction or playing clip
is implemented.

At startup the controller samples the full waypoint segments against the
room collision proxy boxes and the interior walls. The check expands the
actor radius to 0.325 m, including half the sample spacing. That is a
conservative static clearance check. It omits movable clutter and the
decorative toys. The validated floor mesh plane is z=0. The rug is decorative.

The actor is kinematic. Sole alignment and gait timing are visual properties,
and the trajectories are authored animation. Turn-angle quantization,
Gazebo's update interpolation, and reseating both feet during the sit/rise
can still cause visible foot movement. See the [launch guide](QUICKSTART.md)
for duration, probability, pause, and reset controls.
