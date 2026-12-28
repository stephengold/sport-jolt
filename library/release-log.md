# release log for the Sport-Jolt Library

## Version 3.2.3 released on 27 December 2026

+ Updated the Jolt-JNI library to v8.1.0 .
+ Updated the OSHI library to v7.9.1 .

## Version 3.2.2 released on 20 November 2026

+ Updated the Jolt-JNI library to v8.0.0 .
+ Updated the OSHI library to v7.8.0 .

## Version 3.2.1 released on 26 October 2026

+ Updated the Jolt-JNI library to v7.0.0 .  This resulted in removal of
  support for the 32-bit Linux-on-ARM platform.
+ Updated the OSHI library to v7.7.2 .

## Version 3.2.0 released on 19 October 2026

+ Added the `addContactAddedListener()` method
  to the `FunctionalPhysicsApp` class.
+ Updated the Jolt-JNI library to v6.2.0 .
+ Updated the jSnapLoader library to v1.2.0-stable .
+ Updated the OSHI library to v7.7.1 .
+ Began publishing releases from GitHub Actions.

## Version 3.1.0 released on 29 September 2026

Added the `addKeyboardListener()` method to the `FunctionalPhysicsApp` class.

## Version 3.0.1 released on 21 September 2026

Updated the Jolt-JNI library to v6.1.1 .

## Version 3.0.0 released on 9 September 2026

Altered the `FunctionalPhysicsApp` API to enhance compatibility with Clojure.
The arguments to `setPostPhysicsTick()` and `setPrePhysicsTick()`
are now 2-arg consumers instead of 3-arg consumers.

## Version 2.1.2 released on 5 September 2026

+ Bugfix:  `advanceAmount.apply()` might return a `Double`
+ Stopped rendering disabled constraints.
+ Began enabling SnapLoader logging when debugging.

+ Updated the LWJGL libraries to v3.4.3 .
+ Updated the OSHI library to v7.6.1 .

## Version 2.1.1 released on 29 July 2026

+ Bugfix:  failures on Linux platforms that use the Wayland protocol
+ Began ignoring native asserts when JVM asserts are disabled.
+ Added support for Windows_ARM64 platforms.

+ Updated the Jolt-JNI library to v6.0.0 .
+ Updated the LWJGL libraries to v3.4.2 .
+ Updated the OSHI library to v7.4.2 .

## Version 2.1.0 released on 7 July 2026

+ Began distinguishing active kinematic bodies by coloring them a darker gray.
+ Added the `BasePhysicsApp.writeSnapshot()` method.

+ Updated the Jolt-JNI library to v5.2.0 .
+ Updated the JOML library to v1.10.9 .
+ Updated the OSHI library to v7.3.2 .

## Version 2.0.0 released on 2 June 2026

+ Renamed 3 enum values, because `None` is a reserved word in Python:
  + `NormalsOption.None` -> `NormalsOption.NoNormals`
  + `RotateMode.None` -> `RotateMode.Off`
  + `UvsOption.None` -> `UvsOption.NoUvs`

+ Updated the Jolt-JNI library to v5.1.0 .
+ Updated the OSHI library to v7.2.1 .

## Version 1.4.2 released on 20 May 2026

Updated the Jolt-JNI library to v5.0.0 .

## Version 1.4.1 released on 8 May 2026

+ Updated the Jolt-JNI library to v4.3.0 .
+ Updated the OSHI library to v7.1.0 .

## Version 1.4.0 released on 3 May 2026

+ Added a public constructor to `RigidBodyShapeGeometry`.
+ Updated the Jolt-JNI library to v4.2.0 .
+ Updated the OSHI library to v7.0.0 .

## Version 1.3.0 released on 22 April 2026

+ Bugfix:  logic error in `Projections.setZNear()` argument validation
+ Added the `StrandGeometry` class to visualize hair simulations.
+ Added the `loadFileAsBytes()` method to the `Utils` class.
+ Updated the Jolt-JNI library to v4.1.0 .
+ Updated the OSHI library to v6.11.1 .

## Version 1.2.0 released on 8 April 2026

+ Added support for compute systems, including the `getComputeQueue()` and
  `getComputeSystem()` methods.
+ Updated the Jolt-JNI library to v4.0.1 .
+ Updated the OSHI library to v6.11.0 .

## Version 1.1.0 released on 28 March 2026

+ Added an alternative signature for `Camera.setLookDirection()` .
+ Updated the Jolt-JNI library to v3.10.0 .

## Version 1.0.3 released on 9 March 2026

Updated the Jolt-JNI library to v3.9.0 .

## Version 1.0.2 released on 3 March 2026

+ Updated the Jolt-JNI library to v3.8.0 .
+ Updated the OSHI library to v6.10.0 .

## Version 1.0.1 released on 23 February 2026

Updated the Jolt-JNI library to v3.7.0 .

## Version 1.0.0 released on 12 February 2026

+ Updated the Jolt-JNI library to v3.6.0 .
+ Updated the LWJGL library to v3.4.1 .
+ Updated the OSHI library to v6.9.3 .

## Version 0.9.15 released on 7 January 2026

+ Publicized `BasePhysicsApp.addTickListener()`.
+ Updated the Jolt-JNI library to v3.5.2 .

## Version 0.9.14 released on 28 December 2025

+ Bugfix: logic error in `ShapeSummary.matches()`
+ Updated the Jolt-JNI library to v3.5.1 .
+ Updated the OSHI library to v6.9.2 .

## Version 0.9.13 released on 29 October 2025

+ Added the `FunctionalPhysicsApp` class.
+ Added the `BasePhysicsApp.setTimePerStep()` method.
+ Publicized 6 `BasePhysicsApp` methods:
  + 2 `createSystem()` methods
  + `getPhysicsSystem()`
  + `getTempAllocator()`
  + `totalPhysicsNanos()`
  + `totalSimulatedTime()`
+ Took further measures to reduce the amount of garbage generated.
+ Simplified the default debug meshes for convex shapes.
+ Updated the Jolt-JNI library to v3.5.0 .
+ Updated the OSHI library to v6.9.1 .

## Version 0.9.12 released on 30 September 2025

+ Reduced the amount of garbage generated.
+ Updated the Jolt-JNI library to v3.4.0 .

## Version 0.9.11 released on 21 September 2025

+ Implemented new meshing strategies that use support functions.
+ Improved the default meshing strategies for capsules, cylinders,
  tapered capsules, and tapered cylinders.
+ Added Log4j and OSHI to the library's transitive dependencies.
+ Added another public constructor for the `ConstraintGeometry` class.
+ Updated the Jolt-JNI library to v3.3.0 .

## Version 0.9.10 released on 8 September 2025

Updated the Jolt-JNI library to v3.1.0 .

## Version 0.9.9 released on 31 August 2025

Updated the Jolt-JNI library to v3.0.1 .

## Version 0.9.8 released on 30 August 2025

+ Added methods:
  + `BaseApplication.start(String)`
  + `BasePhysicsApp.visualizeBodyShape()`
  + `BasePhysicsApp.visualizeRods()`
+ Added the capability to configure logging and/or a cleaner during startup.
+ Updated the Jolt-JNI library to v3.0.0 .

## Version 0.9.7 released on 10 August 2025

+ Added classes:
  + `RodsGeometry`
  + `RodsMesh`
  + `VerticesGeometry`
  + `VerticesMesh`

+ Made more setters chainable.
+ Added alternative signatures for `setColor()` methods.
+ Added the `BasePhysicsApp.getPhysicsSystem()` method
+ More specific return types.
+ Publicized 4 protected visualization methods in `BasePhysicsApp`.
+ Updated the Jolt-JNI library to v2.2.0 .

## Version 0.9.6 released on 25 July 2025

+ Added constructors and methods:
  + `BaseApplication.setBackgroundColor(float, float, float, float)`
  + `BaseApplication.setLightColor(Vector4fc)`
  + `BoxMesh(float, float, float)`
  + `RigidBodyShapeGeometry.getBodyId()`
  + `RigidBodyShapeGeometry.getBodyVa()`
  + `ShapeSummary(ConstShape, String)`
  + `Utils.toJoltQuaternion(Quaternionfc)`
  + `Utils.toJoltQuaternion(Quaternionfc, Quat)`

+ Publicized the `BasePhysicsApp.meshForShape()` method.
+ Tuned the `PhysicsSystem` sizing heuristics.
+ Updated the Jolt-JNI library to v2.1.0 .

## Version 0.9.5 released on 30 June 2025

Updated the Jolt-JNI library to v2.0.1 and the OSHI library to v6.8.2 .

## Version 0.9.4 released on 18 May 2025

+ API changes:
  + Renamed the `LinksMesh` and `LinksGeometry` classes.
  + Changed the argument type of `Camera.setLocation()`.
  + Changed the return type of `InputManager.destroy()`.
  + Use JOML vectors for efficiency in the `DividedLine` class.

+ Bugfixes:
  + potential for incorrect setting due to `int` overflow in `BasePhysicsApp`

+ Began handling soft bodies in `BasePhysicsApp.visualizeShape()`.
+ Began visualizing heightfield shapes with a checkerboard texture.
+ Updated the Jolt-JNI library to v1.0.0 .

## Version 0.9.3 released on 8 May 2025

+ API change:
  + de-publicize 6 methods in the `BasePhysicsApp` class

+ Bugfixes:
  + `createSystem()` with maxBodies=2 triggers a native assertion
  + failing cast in `BasePhysicsApp.visualizeShape()`
  + `CharacterVirtualShapeGeometry` without a body is never visualized

+ Add the `getTempAllocator()` method to the `BasePhysicsApp` class.
+ Handle characters better in `LocalAxisGeometry`.
+ Add support in `AabbGeometry` to visualize the bounds
  of a `CharacterVirtual` or a `PhysicsSystem`.

## Version 0.9.2 released on 5 May 2025

+ Added 4 methods:
  + `BaseApplication.initialWindowTitle()`
  + `BasePhysicsApp.createSystem(int maxBodies, int numBpLayers)`
    to create a generic `PhysicsSystem`
  + `BasePhysicsApp.totalPhysicsNanos()`
    to report cumulative wall-clock time spent in physics simulation
  + `BasePhysicsApp.totalSimulatedTime()`
    to report total time simulated

## Version 0.9.1 released on 29 April 2025

+ Improved the performance of the `ThousandCubes` demo (see issue #1):
  + Redesigned the `Geometry` and `Transform` classes. (API changes)
+ Replaced `Utils.toHeightArray()` with `toHeightBuffer()`. (API change)

+ bugfix: `ShapeSummary` is vulnerable to re-use of the shape's virtual address

+ Added public classes:
  + `ComGeometry`
  + `ComMesh`
+ Added public methods:
  + `Utils.modulo()` for `int`
  + `Utils.toJomlQuaternion()`
+ Publicized 4 methods in the `Vertex` class.
+ Added 7 more shape textures for use in sprites.
+ Added an option to `ConstraintGeometry` to visualize both pivots.
+ Enhanced `BasePhysicsApp.cleanUp()` to simplify reuse of the `PhysicsSystem`:
  + Began removing all constraints and destroying all bodies.
  + Began hiding all geometries.
+ Suppressed culling of back faces when visualizing `TriangleShape`.
+ Switched to faceted meshes for visualizing `Cylinder` and `TaperedCylinder`.
+ Specified clean extraction of native libraries.
+ Improved reporting of OpenGL errors.
+ Switched to a more flexible implementation of `TempAllocator`.
+ Updated the Jolt-JNI library to v0.9.10 and the OSHI library to v6.8.1 .

## Version 0.9.0 released on 31 March 2025

Initial release, using code adapted from the SPORT project.
