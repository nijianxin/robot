# Robot Studio

Robot Studio is a Chinese-language Android showcase and teach pendant for a
generic six-axis industrial robot. It renders a shaded, metallic robot in an
interactive OpenGL ES 2.0 scene and provides joint jog, Cartesian jog, live pose
readouts, and taught-point trajectory playback.

## Build

Open this repository in Android Studio, or install JDK 17, Gradle 8.7, and
Android SDK 34 (Build Tools 34.0.0), then run:

```sh
gradle assembleDebug
```

The APK is written to `app/build/outputs/apk/debug/robot.apk`. GitHub Actions
also builds and publishes the debug APK as an artifact on pushes to `main` and
on manual runs.

## Controls

- Drag the 3D viewport to orbit; use pinch gestures to zoom.
- Joint mode directly jogs J1–J6.
- Cartesian mode jogs the TCP in world, base, or tool axes; position moves use
  iterative inverse kinematics.
- Teach mode records poses and plays linear, three-point arc, or smooth
  free-form paths.

This is a visualization and teaching demo, not a certified robot controller.
The generated kinematic dimensions and joint limits are illustrative.
