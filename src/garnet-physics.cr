require "garnet-math/vec"
require "garnet-jobs"

{% if flag?(:win32) %}
  @[Link(ldflags: "\"#{__DIR__}/../native/build/garnet-physics.lib\" \"#{__DIR__}/../native/build/box2d.lib\"")]
{% else %}
  @[Link(ldflags: "#{__DIR__}/../native/build/libgarnet-physics.a #{__DIR__}/../native/build/vendor/box2d/src/libbox2d.a")]
{% end %}
lib GarnetBox2D
  # b2EnqueueTaskCallback: (task, itemCount, minRange, taskContext, userContext) -> userTask.
  alias EnqueueTask = Void*, Int32, Int32, Void*, Void* -> Void*
  # b2FinishTaskCallback: (userTask, userContext).
  alias FinishTask = Void*, Void* -> Void

  fun world = gp_world(x : Float32, y : Float32) : UInt32
  fun world_tasks = gp_world_tasks(x : Float32, y : Float32, workers : Int32, enqueue : EnqueueTask, finish : FinishTask,
                                   context : Void*) : UInt32
  fun close = gp_close(world : UInt32)
  fun body = gp_body(world : UInt32, kind : Int32, x : Float32, y : Float32, angle : Float32) : UInt64
  fun box = gp_box(body : UInt64, width : Float32, height : Float32, density : Float32, friction : Float32, restitution : Float32,
                   category : UInt64, mask : UInt64, sensor : Bool, offset_x : Float32, offset_y : Float32, angle : Float32) : UInt64
  fun circle = gp_circle(body : UInt64, x : Float32, y : Float32, radius : Float32, density : Float32, friction : Float32,
                         restitution : Float32, category : UInt64, mask : UInt64, sensor : Bool) : UInt64
  fun capsule = gp_capsule(body : UInt64, x1 : Float32, y1 : Float32, x2 : Float32, y2 : Float32, radius : Float32,
                           density : Float32, friction : Float32, restitution : Float32, category : UInt64, mask : UInt64, sensor : Bool) : UInt64
  fun polygon = gp_polygon(body : UInt64, points : Float32*, count : Int32, radius : Float32, density : Float32, friction : Float32,
                           restitution : Float32, category : UInt64, mask : UInt64, sensor : Bool) : UInt64
  fun distance_joint = gp_distance_joint(world : UInt32, a : UInt64, b : UInt64, ax : Float32, ay : Float32, bx : Float32, by : Float32, length : Float32) : UInt64
  fun revolute_joint = gp_revolute_joint(world : UInt32, a : UInt64, b : UInt64, ax : Float32, ay : Float32, bx : Float32, by : Float32,
                                         enable_limit : Bool, lower_angle : Float32, upper_angle : Float32,
                                         enable_motor : Bool, max_motor_torque : Float32, motor_speed : Float32, collide_connected : Bool) : UInt64
  fun prismatic_joint = gp_prismatic_joint(world : UInt32, a : UInt64, b : UInt64, ax : Float32, ay : Float32, bx : Float32, by : Float32,
                                           axis_x : Float32, axis_y : Float32, enable_limit : Bool, lower_translation : Float32,
                                           upper_translation : Float32, enable_motor : Bool, max_motor_force : Float32,
                                           motor_speed : Float32, collide_connected : Bool) : UInt64
  fun weld_joint = gp_weld_joint(world : UInt32, a : UInt64, b : UInt64, ax : Float32, ay : Float32, bx : Float32, by : Float32,
                                 linear_hertz : Float32, angular_hertz : Float32, linear_damping : Float32, angular_damping : Float32,
                                 collide_connected : Bool) : UInt64
  fun wheel_joint = gp_wheel_joint(world : UInt32, a : UInt64, b : UInt64, ax : Float32, ay : Float32, bx : Float32, by : Float32,
                                   axis_x : Float32, axis_y : Float32, enable_spring : Bool, hertz : Float32, damping : Float32,
                                   enable_limit : Bool, lower_translation : Float32, upper_translation : Float32,
                                   enable_motor : Bool, max_motor_torque : Float32, motor_speed : Float32, collide_connected : Bool) : UInt64
  fun motor_joint = gp_motor_joint(world : UInt32, a : UInt64, b : UInt64, offset_x : Float32, offset_y : Float32,
                                   angular_offset : Float32, max_force : Float32, max_torque : Float32,
                                   correction_factor : Float32, collide_connected : Bool) : UInt64
  fun destroy_joint = gp_destroy_joint(joint : UInt64)
  fun destroy = gp_destroy(body : UInt64)
  fun impulse = gp_impulse(body : UInt64, x : Float32, y : Float32)
  fun velocity = gp_velocity(body : UInt64, x : Float32, y : Float32)
  fun teleport = gp_teleport(body : UInt64, x : Float32, y : Float32, angle : Float32)
  fun pose = gp_pose(body : UInt64, values : Float32*)
  fun step = gp_step(world : UInt32, seconds : Float32, substeps : Int32)
  fun contacts = gp_contacts(world : UInt32, ending : Bool, sensor : Bool) : Int32
  fun contact = gp_contact(world : UInt32, ending : Bool, sensor : Bool, index : Int32, shapes : UInt64*)
  fun raycast = gp_raycast(world : UInt32, x : Float32, y : Float32, tx : Float32, ty : Float32, category : UInt64, mask : UInt64,
                           exclude : UInt64, shape : UInt64*, values : Float32*) : Bool
  fun shapecast = gp_shapecast(world : UInt32, points : Float32*, count : Int32, radius : Float32, tx : Float32, ty : Float32,
                               category : UInt64, mask : UInt64, exclude : UInt64, shape : UInt64*, values : Float32*) : Bool
  fun overlap = gp_overlap(world : UInt32, points : Float32*, count : Int32, radius : Float32, category : UInt64, mask : UInt64,
                           shapes : UInt64*, capacity : Int32) : Int32
end

# Base class for every error raised by Garnet shards.
#
# Each shard raises its own `Error` subclass (for example
# `Garnet::Physics::Error`), so `rescue Garnet::Error` catches any engine
# failure. `ArgumentError` stays reserved for invalid arguments. Shards that
# do not depend on one another each reopen this class with this same
# declaration, so whichever loads first defines it.
class Garnet::Error < Exception
end

# Fixed-step 2D rigid-body simulation backed by Box2D.
#
# Units are meters, radians and seconds. Screen-style coordinates are Y-down,
# so the default gravity is `+9.81` on Y (see `DEFAULT_GRAVITY`).
module Garnet::Physics
  # Raised for closed worlds, stale or foreign handles and native failures.
  class Error < Garnet::Error
  end

  # Collision layer bitmask type shared with `garnet-physics3d`.
  alias Bits = UInt32

  # Bitmask matching every collision layer.
  ALL_BITS = UInt32::MAX

  # Converts a layer bitmask to `Bits`, accepting `UInt64::MAX` as "all layers"
  # for code written against the earlier 64-bit masks.
  def self.bits(value : Int) : Bits
    return ALL_BITS if value == UInt64::MAX
    raise ArgumentError.new("Collision bits must fit in UInt32") unless 0 <= value <= UInt32::MAX
    value.to_u32
  end

  # A 2D vector in meters (or meters per second).
  #
  # The same type as `Garnet::Math::Vec2`, so physics, scene and input
  # vectors interoperate without conversion.
  alias Vec2 = Garnet::Math::Vec2

  # Identifies one body in one physics world. A removed handle never resolves again.
  record Body, world : UInt64, serial : UInt64 do
    # Alias of `#serial`, matching `Physics3D::Body#id`.
    def id : UInt64
      serial
    end
  end

  # Identifies one joint in one physics world.
  record Joint, world : UInt64, serial : UInt64

  # Body simulation mode. Names match `Garnet::Physics3D::BodyKind`.
  enum BodyKind
    # Never moves; infinite mass.
    Static
    # Moves by velocity only; unaffected by forces and collisions.
    Kinematic
    # Fully simulated.
    Dynamic
  end

  # Alias matching the earlier 3D name. Prefer `BodyKind`.
  alias Kind = BodyKind

  # Defines the material and filter fields shared by every collider shape.
  # :nodoc:
  macro shape_material
    # Mass per square meter.
    getter density : Float32
    # Coulomb friction coefficient.
    getter friction : Float32
    # Bounciness from zero to one.
    getter restitution : Float32
    # Layers this shape belongs to.
    getter category : Bits
    # Layers this shape collides with.
    getter mask : Bits
    # Reports overlaps through triggers without a collision response.
    getter? sensor : Bool

    # :nodoc:
    def validate_material : Nil
      unless offset.finite? && {angle, density, friction, restitution}.all?(&.finite?) &&
             density > 0 && friction >= 0 && (0_f32..1_f32).includes?(restitution)
        raise ArgumentError.new("Invalid collider placement or material")
      end
    end

    # Retained for record-style positional access.
    def sensor : Bool
      @sensor
    end
  end

  # A box collider measured by full width and height, centered at *offset*.
  struct BoxShape
    getter width : Float32
    getter height : Float32
    # Body-local center.
    getter offset : Vec2
    # Body-local rotation in radians.
    getter angle : Float32
    Physics.shape_material

    def initialize(width : Number, height : Number, offset : Vec2 = Vec2.zero, angle : Number = 0_f32,
                   density : Number = 1_f32, friction : Number = 0.6_f32, restitution : Number = 0_f32,
                   category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false)
      @width, @height, @offset, @angle = width.to_f32, height.to_f32, offset, angle.to_f32
      @density, @friction, @restitution = density.to_f32, friction.to_f32, restitution.to_f32
      @category, @mask, @sensor = Physics.bits(category), Physics.bits(mask), sensor
    end

    # Creates a box from half extents, matching `Physics3D::World#box`.
    def self.half(half : Vec2, *, offset : Vec2 = Vec2.zero, angle : Number = 0_f32, density : Number = 1_f32,
                  friction : Number = 0.6_f32, restitution : Number = 0_f32, category : Int = 1_u32,
                  mask : Int = ALL_BITS, sensor : Bool = false) : self
      new(half.x * 2, half.y * 2, offset, angle, density, friction, restitution, category, mask, sensor)
    end

    # :nodoc:
    def validate : Nil
      validate_material
      unless width.finite? && height.finite? && width >= 0.01_f32 && height >= 0.01_f32
        raise ArgumentError.new("Invalid box geometry or material")
      end
    end

    # :nodoc:
    def proxy(buffer : StaticArray(Float32, 16)*, at : Vec2, rotation : Float32) : {Int32, Float32}
      hw, hh = width * 0.5_f32, height * 0.5_f32
      {Vec2.new(-hw, -hh), Vec2.new(hw, -hh), Vec2.new(hw, hh), Vec2.new(-hw, hh)}.each_with_index do |corner, index|
        point = at + (offset + corner.rotate(angle)).rotate(rotation)
        buffer.value[index * 2] = point.x
        buffer.value[index * 2 + 1] = point.y
      end
      {4, 0_f32}
    end
  end

  # A circle collider centered at *offset*.
  struct CircleShape
    getter radius : Float32
    # Body-local center.
    getter offset : Vec2
    # Unused by circles; present so every shape shares placement fields.
    getter angle : Float32 = 0_f32
    Physics.shape_material

    def initialize(radius : Number, *, @offset : Vec2 = Vec2.zero, density : Number = 1_f32, friction : Number = 0.6_f32,
                   restitution : Number = 0_f32, category : Int = 1_u32, mask : Int = ALL_BITS, @sensor : Bool = false)
      @radius = radius.to_f32
      @density, @friction, @restitution = density.to_f32, friction.to_f32, restitution.to_f32
      @category, @mask = Physics.bits(category), Physics.bits(mask)
    end

    # :nodoc:
    def validate : Nil
      validate_material
      raise ArgumentError.new("Expected a positive finite circle radius") unless radius.finite? && radius >= 0.005_f32
    end

    # :nodoc:
    def proxy(buffer : StaticArray(Float32, 16)*, at : Vec2, rotation : Float32) : {Int32, Float32}
      center = at + offset.rotate(rotation)
      buffer.value[0], buffer.value[1] = center.x, center.y
      {1, radius}
    end
  end

  # A capsule collider: a segment of length `2 * half_height` along the local
  # Y axis, inflated by *radius*. Matches `Physics3D::World#capsule`.
  struct CapsuleShape
    getter half_height : Float32
    getter radius : Float32
    # Body-local center.
    getter offset : Vec2
    # Body-local rotation in radians.
    getter angle : Float32
    Physics.shape_material

    def initialize(half_height : Number, radius : Number, *, @offset : Vec2 = Vec2.zero, angle : Number = 0_f32,
                   density : Number = 1_f32, friction : Number = 0.6_f32, restitution : Number = 0_f32,
                   category : Int = 1_u32, mask : Int = ALL_BITS, @sensor : Bool = false)
      @half_height, @radius, @angle = half_height.to_f32, radius.to_f32, angle.to_f32
      @density, @friction, @restitution = density.to_f32, friction.to_f32, restitution.to_f32
      @category, @mask = Physics.bits(category), Physics.bits(mask)
    end

    # :nodoc:
    def validate : Nil
      validate_material
      unless half_height.finite? && radius.finite? && half_height >= 0.005_f32 && radius >= 0.005_f32
        raise ArgumentError.new("Expected a positive capsule half-height and radius")
      end
    end

    # :nodoc:
    def centers : {Vec2, Vec2}
      axis = Vec2.new(0_f32, half_height).rotate(angle)
      {offset - axis, offset + axis}
    end

    # :nodoc:
    def proxy(buffer : StaticArray(Float32, 16)*, at : Vec2, rotation : Float32) : {Int32, Float32}
      centers.each_with_index do |center, index|
        point = at + center.rotate(rotation)
        buffer.value[index * 2] = point.x
        buffer.value[index * 2 + 1] = point.y
      end
      {2, radius}
    end
  end

  # A convex polygon collider of 3 to 8 body-local points, optionally rounded.
  #
  # The convex hull of *points* is used; collinear or degenerate input raises
  # `ArgumentError` when the body is created.
  struct PolygonShape
    # Maximum number of polygon vertices supported by Box2D.
    MAX_POINTS = 8

    getter points : Array(Vec2)
    # Rounding radius added around the hull.
    getter radius : Float32
    # Body-local translation applied to every point.
    getter offset : Vec2
    # Body-local rotation in radians applied to every point.
    getter angle : Float32
    Physics.shape_material

    def initialize(points : Indexable(Vec2), *, radius : Number = 0_f32, @offset : Vec2 = Vec2.zero, angle : Number = 0_f32,
                   density : Number = 1_f32, friction : Number = 0.6_f32, restitution : Number = 0_f32,
                   category : Int = 1_u32, mask : Int = ALL_BITS, @sensor : Bool = false)
      @points = points.to_a
      @radius, @angle = radius.to_f32, angle.to_f32
      @density, @friction, @restitution = density.to_f32, friction.to_f32, restitution.to_f32
      @category, @mask = Physics.bits(category), Physics.bits(mask)
    end

    # :nodoc:
    def validate : Nil
      validate_material
      unless (3..MAX_POINTS).includes?(points.size) && points.all?(&.finite?) && radius.finite? && radius >= 0
        raise ArgumentError.new("Expected 3 to #{MAX_POINTS} finite polygon points and a nonnegative radius")
      end
    end

    # :nodoc:
    def proxy(buffer : StaticArray(Float32, 16)*, at : Vec2, rotation : Float32) : {Int32, Float32}
      points.each_with_index do |local, index|
        point = at + (offset + local.rotate(angle)).rotate(rotation)
        buffer.value[index * 2] = point.x
        buffer.value[index * 2 + 1] = point.y
      end
      {points.size, radius}
    end
  end

  # Any collider shape accepted by `World#compound` and the query methods.
  alias Shape = BoxShape | CircleShape | CapsuleShape | PolygonShape

  # A body's position, rotation and linear velocity.
  record Pose, position : Vec2, angle : Float32, velocity : Vec2

  # Whether a contact or trigger transition began or ended this step.
  enum ContactKind
    Begin
    End
  end

  # One begin or end transition between two bodies.
  #
  # For triggers, `first` is the sensor body and `second` the visitor.
  # The same shape is used by `Garnet::Physics3D::Contact`.
  struct Contact
    getter kind : ContactKind
    getter first : Body
    getter second : Body

    def initialize(@kind : ContactKind, @first : Body, @second : Body)
    end

    # Creates a transition from a began flag, matching the 3D constructor.
    def self.new(first : Body, second : Body, began : Bool) : self
      new(began ? ContactKind::Begin : ContactKind::End, first, second)
    end

    # Reports whether the bodies started touching.
    def began? : Bool
      kind.begin?
    end

    # Reports whether the bodies stopped touching.
    def ended? : Bool
      kind.end?
    end

    # Reports whether *body* is one of the endpoints.
    def involves?(body : Body) : Bool
      first == body || second == body
    end

    @[Deprecated("Use `first`.")]
    def a : Body
      first
    end

    @[Deprecated("Use `second`.")]
    def b : Body
      second
    end
  end

  # The closest query hit: the body, distance along the cast, point and surface normal.
  record Hit, body : Body, distance : Float32, point : Vec2, normal : Vec2

  # Poses and transitions copied from one step. Survives later steps and `World#close`.
  class Frame
    # Step counter after this step, starting at 1.
    getter tick : UInt64

    def initialize(@tick, poses : Hash(Body, Pose), contacts : Array(Contact), triggers = [] of Contact)
      @poses = poses.dup
      @contacts = contacts.dup
      @triggers = triggers.dup
    end

    @[Deprecated("Use `tick`.")]
    def sequence : UInt64
      tick
    end

    # Returns the pose of *body* at this step. Raises `KeyError` if absent.
    def pose(body : Body) : Pose
      @poses[body]
    end

    # Returns the pose of *body* at this step, or `nil`.
    def pose?(body : Body) : Pose?
      @poses[body]?
    end

    # Contact transitions of this step.
    def contacts : Array(Contact)
      @contacts.dup
    end

    # Sensor transitions of this step.
    def triggers : Array(Contact)
      @triggers.dup
    end
  end

  # One fixed-step Box2D world, used on the thread that created it.
  class World
    # Gravity pointing down in Y-down screen coordinates.
    DEFAULT_GRAVITY = Vec2.new(0_f32, 9.81_f32)

    private record NativeBody, id : UInt64, shapes : Array(UInt64), kind : BodyKind, descriptors : Array(Shape)
    private record NativeJoint, id : UInt64, a : Body, b : Body, anchor_a : Vec2 = Vec2.zero, anchor_b : Vec2 = Vec2.zero
    @@serial = Atomic(UInt64).new(0)
    @@live = Atomic(Int32).new(0)
    @owner = Thread.current
    @identity : UInt64 = @@serial.add(1_u64)
    @native = 0_u32
    @next_body = 0_u64
    @next_joint = 0_u64
    @bodies = {} of Body => NativeBody
    @joints = {} of Joint => NativeJoint
    @shape_bodies = {} of UInt64 => Body
    @removed_shapes = {} of UInt64 => Body
    @contacts = [] of Contact
    @triggers = [] of Contact
    @proxy = StaticArray(Float32, 16).new(0_f32)
    @overlaps = Array(UInt64).new(64, 0_u64)
    # Duration of one step in seconds.
    getter timestep : Float32
    # Solver substeps per step.
    getter substeps : Int32
    # Number of completed steps.
    getter tick = 0_u64
    # The task system spreading Box2D's internal work over `jobs`, or `nil`
    # when the world steps on its owner thread only.
    getter tasks : TaskSystem?

    # Creates a world. *gravity* is in meters per second squared; the default
    # points down the Y-down screen axis.
    #
    # Pass *jobs* (usually `world.jobs` or `Garnet::Jobs.shared`) to run
    # Box2D's broad phase, narrow phase, solver and body finalization on that
    # pool through a `TaskSystem`. Results are bit-for-bit identical with and
    # without it, and with any worker count. Without `-Dpreview_mt` the pool
    # has no workers and the work runs on the owner thread as before.
    def initialize(gravity = DEFAULT_GRAVITY, @timestep = 1_f32/60, @substeps = 4, *, jobs : Garnet::Jobs? = nil)
      unless gravity.finite? && timestep.finite? && 0 < timestep <= 0.1_f32 && (1..16).includes?(substeps)
        raise ArgumentError.new("Invalid physics step configuration")
      end
      @tasks = jobs.try { |pool| TaskSystem.new(pool) }
      @native = create_native(gravity)
      if @native == 0
        # Box2D has a fixed number of world slots. Worlds dropped without
        # `#close` hold theirs until the owner drains its release queue.
        Garnet::ReleaseQueue.drain_current
        @native = create_native(gravity)
      end
      raise Error.new("Box2D world capacity exhausted") if @native == 0
      @@live.add(1)
    end

    private def create_native(gravity : Vec2) : UInt32
      if tasks = @tasks
        GarnetBox2D.world_tasks(gravity.x, gravity.y, tasks.worker_count,
          ->TaskSystem.enqueue_callback(Void*, Int32, Int32, Void*, Void*),
          ->TaskSystem.finish_callback(Void*, Void*), Box(TaskSystem).box(tasks))
      else
        GarnetBox2D.world(gravity.x, gravity.y)
      end
    end

    # Returns the number of native Box2D worlds created and not yet released,
    # either by `#close` or by a finalizer release drained on the owner
    # thread. Useful for leak checks.
    def self.live_count : Int32
      @@live.get
    end

    # Returns the job pool Box2D's work runs on, or `nil`.
    def jobs : Garnet::Jobs?
      @tasks.try(&.jobs)
    end

    # Alias of `#timestep`, matching `Physics3D::World#seconds`.
    def seconds : Float32
      timestep
    end

    # Creates a single-box body measured by full *width* and *height*.
    def box(kind : BodyKind, position : Vec2, width : Number, height : Number,
            angle : Number = 0_f32, density : Number = 1_f32, friction : Number = 0.6_f32,
            restitution : Number = 0_f32, *, category : Int = 1_u32, mask : Int = ALL_BITS,
            sensor : Bool = false) : Body
      width, height, angle, density, friction, restitution = width.to_f32, height.to_f32, angle.to_f32, density.to_f32, friction.to_f32, restitution.to_f32
      compound(kind, position, [BoxShape.new(width, height, density: density, friction: friction,
        restitution: restitution, category: category, mask: mask, sensor: sensor)] of Shape, angle: angle)
    end

    # Creates a single-box body from *half* extents at *at*, matching `Physics3D::World#box`.
    def box(kind : BodyKind, *, half : Vec2, at : Vec2 = Vec2.zero, angle : Number = 0_f32, density : Number = 1_f32,
            friction : Number = 0.6_f32, restitution : Number = 0_f32, category : Int = 1_u32, mask : Int = ALL_BITS,
            sensor : Bool = false) : Body
      shape = BoxShape.half(half, density: density, friction: friction, restitution: restitution,
        category: category, mask: mask, sensor: sensor)
      compound(kind, [shape] of Shape, at: at, angle: angle)
    end

    # Creates a single-circle body.
    def circle(kind : BodyKind, radius : Number, *, at : Vec2 = Vec2.zero, angle : Number = 0_f32, density : Number = 1_f32,
               friction : Number = 0.6_f32, restitution : Number = 0_f32, category : Int = 1_u32, mask : Int = ALL_BITS,
               sensor : Bool = false) : Body
      shape = CircleShape.new(radius, density: density, friction: friction, restitution: restitution,
        category: category, mask: mask, sensor: sensor)
      compound(kind, [shape] of Shape, at: at, angle: angle)
    end

    # Creates a single-capsule body aligned with the local Y axis.
    def capsule(kind : BodyKind, half_height : Number, radius : Number, *, at : Vec2 = Vec2.zero, angle : Number = 0_f32,
                density : Number = 1_f32, friction : Number = 0.6_f32, restitution : Number = 0_f32,
                category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false) : Body
      shape = CapsuleShape.new(half_height, radius, density: density, friction: friction, restitution: restitution,
        category: category, mask: mask, sensor: sensor)
      compound(kind, [shape] of Shape, at: at, angle: angle)
    end

    # Creates a single convex polygon body from 3 to 8 body-local points.
    def polygon(kind : BodyKind, points : Indexable(Vec2), *, radius : Number = 0_f32, at : Vec2 = Vec2.zero,
                angle : Number = 0_f32, density : Number = 1_f32, friction : Number = 0.6_f32, restitution : Number = 0_f32,
                category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false) : Body
      shape = PolygonShape.new(points, radius: radius, density: density, friction: friction, restitution: restitution,
        category: category, mask: mask, sensor: sensor)
      compound(kind, [shape] of Shape, at: at, angle: angle)
    end

    # Creates one body at *position* from several shapes.
    def compound(kind : BodyKind, position : Vec2, shapes : Indexable(Shape), *, angle : Number = 0_f32) : Body
      angle = angle.to_f32
      compound(kind, shapes, at: position, angle: angle)
    end

    # Creates one body at *at* from several shapes, matching `Physics3D::World#compound`.
    def compound(kind : BodyKind, shapes : Indexable(Shape), *, at : Vec2 = Vec2.zero, angle : Number = 0_f32) : Body
      native = handle
      angle = angle.to_f32
      raise ArgumentError.new("Invalid compound body pose or empty shapes") unless at.finite? && angle.finite? && !shapes.empty?
      shapes.each &.validate
      id = GarnetBox2D.body(native, kind.value, at.x, at.y, angle)
      raise Error.new("Box2D body capacity exhausted") if id == 0
      begin
        handles = shapes.map do |shape|
          result = create_shape(id, shape)
          raise ArgumentError.new("Box2D rejected #{shape.class.name} geometry") if result == 0
          result
        end.to_a
      rescue ex
        GarnetBox2D.destroy(id)
        raise ex
      end
      @next_body += 1
      body = Body.new(@identity, @next_body)
      @bodies[body] = NativeBody.new(id, handles, kind, shapes.to_a)
      handles.each { |shape| @shape_bodies[shape] = body }
      body
    end

    # :ditto:
    def compound(kind : BodyKind, position : Vec2, shapes : Indexable(BoxShape), *, angle : Number = 0_f32) : Body
      angle = angle.to_f32
      compound(kind, shapes.map(&.as(Shape)).to_a, at: position, angle: angle)
    end

    private def create_shape(id : UInt64, shape : BoxShape) : UInt64
      GarnetBox2D.box(id, shape.width, shape.height, shape.density, shape.friction, shape.restitution,
        shape.category.to_u64, shape.mask.to_u64, shape.sensor?, shape.offset.x, shape.offset.y, shape.angle)
    end

    private def create_shape(id : UInt64, shape : CircleShape) : UInt64
      GarnetBox2D.circle(id, shape.offset.x, shape.offset.y, shape.radius, shape.density, shape.friction, shape.restitution,
        shape.category.to_u64, shape.mask.to_u64, shape.sensor?)
    end

    private def create_shape(id : UInt64, shape : CapsuleShape) : UInt64
      first, second = shape.centers
      GarnetBox2D.capsule(id, first.x, first.y, second.x, second.y, shape.radius, shape.density, shape.friction,
        shape.restitution, shape.category.to_u64, shape.mask.to_u64, shape.sensor?)
    end

    private def create_shape(id : UInt64, shape : PolygonShape) : UInt64
      shape.proxy(pointerof(@proxy), Vec2.zero, 0_f32)
      GarnetBox2D.polygon(id, @proxy.to_unsafe, shape.points.size, shape.radius, shape.density, shape.friction,
        shape.restitution, shape.category.to_u64, shape.mask.to_u64, shape.sensor?)
    end

    # Constrains the distance between body-local anchors of two bodies.
    def distance_joint(first : Body, second : Body, length : Number, *,
                       first_anchor = Vec2.zero, second_anchor = Vec2.zero) : Joint
      length = length.to_f32
      unless first != second && length.finite? && length > 0 && first_anchor.finite? && second_anchor.finite?
        raise ArgumentError.new("Invalid distance joint")
      end
      id = GarnetBox2D.distance_joint(handle, native_body(first).id, native_body(second).id,
        first_anchor.x, first_anchor.y, second_anchor.x, second_anchor.y, length)
      raise Error.new("Box2D could not create distance joint") if id == 0
      @next_joint += 1
      joint = Joint.new(@identity, @next_joint)
      @joints[joint] = NativeJoint.new(id, first, second, first_anchor, second_anchor)
      joint
    end

    # Constrains two bodies to rotate around shared local anchors (hinge), with optional angle limits and motor.
    def revolute_joint(first : Body, second : Body, *, first_anchor = Vec2.zero, second_anchor = Vec2.zero,
                       enable_limit : Bool = false, lower_angle : Number = 0_f32, upper_angle : Number = 0_f32,
                       enable_motor : Bool = false, max_motor_torque : Number = 0_f32, motor_speed : Number = 0_f32,
                       collide_connected : Bool = false) : Joint
      unless first != second && first_anchor.finite? && second_anchor.finite?
        raise ArgumentError.new("Invalid revolute joint")
      end
      id = GarnetBox2D.revolute_joint(handle, native_body(first).id, native_body(second).id,
        first_anchor.x, first_anchor.y, second_anchor.x, second_anchor.y,
        enable_limit, lower_angle.to_f32, upper_angle.to_f32,
        enable_motor, max_motor_torque.to_f32, motor_speed.to_f32, collide_connected)
      register_joint(id, first, second, first_anchor, second_anchor, "revolute")
    end

    # Constrains two bodies to slide along *axis* in *first*'s local frame, with optional limits and motor.
    def prismatic_joint(first : Body, second : Body, axis : Vec2, *, first_anchor = Vec2.zero, second_anchor = Vec2.zero,
                        enable_limit : Bool = false, lower_translation : Number = 0_f32, upper_translation : Number = 0_f32,
                        enable_motor : Bool = false, max_motor_force : Number = 0_f32, motor_speed : Number = 0_f32,
                        collide_connected : Bool = false) : Joint
      unless first != second && first_anchor.finite? && second_anchor.finite? && axis.finite? && axis.length > 0
        raise ArgumentError.new("Invalid prismatic joint")
      end
      id = GarnetBox2D.prismatic_joint(handle, native_body(first).id, native_body(second).id,
        first_anchor.x, first_anchor.y, second_anchor.x, second_anchor.y, axis.x, axis.y,
        enable_limit, lower_translation.to_f32, upper_translation.to_f32,
        enable_motor, max_motor_force.to_f32, motor_speed.to_f32, collide_connected)
      register_joint(id, first, second, first_anchor, second_anchor, "prismatic")
    end

    # Rigidly (or compliantly) welds two bodies together at their local anchors.
    def weld_joint(first : Body, second : Body, *, first_anchor = Vec2.zero, second_anchor = Vec2.zero,
                   linear_hertz : Number = 0_f32, angular_hertz : Number = 0_f32,
                   linear_damping : Number = 1_f32, angular_damping : Number = 1_f32,
                   collide_connected : Bool = false) : Joint
      unless first != second && first_anchor.finite? && second_anchor.finite?
        raise ArgumentError.new("Invalid weld joint")
      end
      id = GarnetBox2D.weld_joint(handle, native_body(first).id, native_body(second).id,
        first_anchor.x, first_anchor.y, second_anchor.x, second_anchor.y,
        linear_hertz.to_f32, angular_hertz.to_f32, linear_damping.to_f32, angular_damping.to_f32, collide_connected)
      register_joint(id, first, second, first_anchor, second_anchor, "weld")
    end

    # Connects a wheel body to a chassis with suspension along *axis* and optional drive motor.
    def wheel_joint(first : Body, second : Body, axis : Vec2 = Vec2.new(0_f32, 1_f32), *,
                    first_anchor = Vec2.zero, second_anchor = Vec2.zero,
                    enable_spring : Bool = true, hertz : Number = 4_f32, damping : Number = 0.7_f32,
                    enable_limit : Bool = false, lower_translation : Number = -0.25_f32, upper_translation : Number = 0.25_f32,
                    enable_motor : Bool = false, max_motor_torque : Number = 0_f32, motor_speed : Number = 0_f32,
                    collide_connected : Bool = false) : Joint
      unless first != second && first_anchor.finite? && second_anchor.finite? && axis.finite? && axis.length > 0
        raise ArgumentError.new("Invalid wheel joint")
      end
      id = GarnetBox2D.wheel_joint(handle, native_body(first).id, native_body(second).id,
        first_anchor.x, first_anchor.y, second_anchor.x, second_anchor.y, axis.x, axis.y,
        enable_spring, hertz.to_f32, damping.to_f32,
        enable_limit, lower_translation.to_f32, upper_translation.to_f32,
        enable_motor, max_motor_torque.to_f32, motor_speed.to_f32, collide_connected)
      register_joint(id, first, second, first_anchor, second_anchor, "wheel")
    end

    # Drives *second* toward a target linear/angular offset in *first*'s frame with bounded force/torque.
    def motor_joint(first : Body, second : Body, *, linear_offset = Vec2.zero, angular_offset : Number = 0_f32,
                    max_force : Number = 10_f32, max_torque : Number = 10_f32, correction_factor : Number = 0.3_f32,
                    collide_connected : Bool = false) : Joint
      unless first != second && linear_offset.finite? && angular_offset.to_f32.finite?
        raise ArgumentError.new("Invalid motor joint")
      end
      id = GarnetBox2D.motor_joint(handle, native_body(first).id, native_body(second).id,
        linear_offset.x, linear_offset.y, angular_offset.to_f32,
        max_force.to_f32, max_torque.to_f32, correction_factor.to_f32, collide_connected)
      register_joint(id, first, second, Vec2.zero, Vec2.zero, "motor")
    end

    private def register_joint(id : UInt64, first : Body, second : Body, anchor_a : Vec2, anchor_b : Vec2, kind : String) : Joint
      raise Error.new("Box2D could not create #{kind} joint") if id == 0
      @next_joint += 1
      joint = Joint.new(@identity, @next_joint)
      @joints[joint] = NativeJoint.new(id, first, second, anchor_a, anchor_b)
      joint
    end

    # Removes *joint*. Raises `Error` for a stale or foreign joint.
    def remove_joint(joint : Joint) : Nil
      handle
      entry = @joints.delete(joint) || raise Error.new("Joint belongs to another world or has been destroyed")
      GarnetBox2D.destroy_joint(entry.id)
    end

    @[Deprecated("Use `remove_joint`.")]
    def destroy_joint(joint : Joint) : Nil
      remove_joint(joint)
    end

    # Returns the current pose of *body*.
    def pose(body : Body) : Pose
      read_pose(native_body(body).id)
    end

    # Returns the current position of *body*.
    def position(body : Body) : Vec2
      pose(body).position
    end

    # Reports whether *body* belongs to this open world and has not been removed.
    def includes?(body : Body) : Bool
      @native != 0 && body.world == @identity && @bodies.has_key?(body)
    end

    # Removes *body* and its joints. Its end transitions are still reported by the next step.
    def remove(body : Body) : Nil
      native = native_body(body)
      GarnetBox2D.destroy(native.id)
      @bodies.delete(body)
      @joints.reject! { |_, joint| joint.a == body || joint.b == body }
      native.shapes.each do |shape|
        @shape_bodies.delete(shape)
        @removed_shapes[shape] = body
      end
    end

    @[Deprecated("Use `remove`.")]
    def destroy(body : Body) : Nil
      remove(body)
    end

    # Applies a linear impulse at the center of mass.
    def impulse(body : Body, impulse : Vec2) : Nil
      raise ArgumentError.new("Invalid impulse") unless impulse.finite?
      GarnetBox2D.impulse(native_body(body).id, impulse.x, impulse.y)
    end

    # Sets the linear velocity.
    def velocity(body : Body, velocity : Vec2) : Nil
      raise ArgumentError.new("Invalid velocity") unless velocity.finite?
      GarnetBox2D.velocity(native_body(body).id, velocity.x, velocity.y)
    end

    # Sets the linear velocity needed to reach a world-space position in one step.
    # Reapply a stationary target each tick to hold it.
    def kinematic_target(body : Body, position : Vec2) : Nil
      native = native_body(body)
      raise ArgumentError.new("Expected a kinematic body") unless native.kind.kinematic?
      current = read_pose(native.id).position
      velocity(body, Vec2.new((position.x - current.x) / timestep, (position.y - current.y) / timestep))
    end

    # Moves *body* instantly without sweeping.
    def teleport(body : Body, position : Vec2, angle : Number = 0_f32) : Nil
      angle = angle.to_f32
      raise ArgumentError.new("Invalid transform") unless position.finite? && angle.finite?
      GarnetBox2D.teleport(native_body(body).id, position.x, position.y, angle)
    end

    # Advances one configured timestep without copying poses.
    #
    # Read `#pose`, `#contacts`, `#triggers`, `#each_contact` or `#each_trigger`
    # afterwards. Prefer this in per-tick systems.
    def advance : Nil
      native = handle
      GarnetBox2D.step(native, timestep, substeps)
      @tick += 1
      if (tasks = @tasks) && (failure = tasks.take_error)
        raise Error.new("Box2D task system failed: #{failure.message}", cause: failure)
      end
      read_events(native, @contacts, sensor: false)
      read_events(native, @triggers, sensor: true)
      @removed_shapes.clear
    end

    # Advances one configured timestep and returns a `Frame` with copied poses and transitions.
    def step : Frame
      advance
      poses = @bodies.to_h { |body, info| {body, read_pose(info.id)} }
      Frame.new(@tick, poses, @contacts, @triggers)
    end

    # Alias of `#step`, matching `Physics3D::World#step_frame`.
    def step_frame : Frame
      step
    end

    # Contact transitions from the most recent step.
    def contacts : Array(Contact)
      @contacts.dup
    end

    # Sensor transitions from the most recent step. `Contact#first` is the sensor.
    def triggers : Array(Contact)
      @triggers.dup
    end

    # Yields each contact transition from the most recent step without copying.
    def each_contact(& : Contact ->) : Nil
      @contacts.each { |contact| yield contact }
    end

    # Yields each sensor transition from the most recent step without copying.
    def each_trigger(& : Contact ->) : Nil
      @triggers.each { |contact| yield contact }
    end

    # Casts a ray and returns the closest non-sensor hit within *distance*.
    def raycast(from : Vec2, direction : Vec2, distance : Number, *, exclude : Body? = nil,
                category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      translation = cast_translation(from, direction, distance)
      shape = 0_u64
      values = StaticArray(Float32, 5).new(0_f32)
      if GarnetBox2D.raycast(handle, from.x, from.y, translation.x, translation.y, Physics.bits(category).to_u64,
           Physics.bits(mask).to_u64, excluded(exclude), pointerof(shape), values.to_unsafe)
        hit(shape, values, distance)
      end
    end

    # Sweeps a circle and returns the closest non-sensor hit, matching `Physics3D::World#spherecast`.
    def circlecast(from : Vec2, radius : Number, direction : Vec2, distance : Number, *, exclude : Body? = nil,
                   category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      shapecast(CircleShape.new(radius), direction, distance, at: from, exclude: exclude, category: category, mask: mask)
    end

    # Sweeps *shape* placed at *at* and *angle* and returns the closest non-sensor hit.
    def shapecast(shape : Shape, direction : Vec2, distance : Number, *, at : Vec2 = Vec2.zero, angle : Number = 0_f32,
                  exclude : Body? = nil, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      shape.validate
      translation = cast_translation(at, direction, distance)
      count, radius = shape.proxy(pointerof(@proxy), at, angle.to_f32)
      shape_id = 0_u64
      values = StaticArray(Float32, 5).new(0_f32)
      if GarnetBox2D.shapecast(handle, @proxy.to_unsafe, count, radius, translation.x, translation.y,
           Physics.bits(category).to_u64, Physics.bits(mask).to_u64, excluded(exclude), pointerof(shape_id), values.to_unsafe)
        hit(shape_id, values, distance)
      end
    end

    # Returns the distinct non-sensor bodies overlapping *shape* placed at *at* and *angle*.
    def overlap(shape : Shape, *, at : Vec2 = Vec2.zero, angle : Number = 0_f32, category : Int = ALL_BITS,
                mask : Int = ALL_BITS) : Array(Body)
      result = [] of Body
      overlap(shape, at: at, angle: angle, category: category, mask: mask) { |body| result << body }
      result
    end

    # Yields each distinct non-sensor body overlapping *shape*, without allocating a result array.
    def overlap(shape : Shape, *, at : Vec2 = Vec2.zero, angle : Number = 0_f32, category : Int = ALL_BITS,
                mask : Int = ALL_BITS, & : Body ->) : Nil
      shape.validate
      raise ArgumentError.new("Invalid overlap placement") unless at.finite? && angle.to_f32.finite?
      native = handle
      count, radius = shape.proxy(pointerof(@proxy), at, angle.to_f32)
      category, mask = Physics.bits(category).to_u64, Physics.bits(mask).to_u64
      found = GarnetBox2D.overlap(native, @proxy.to_unsafe, count, radius, category, mask, @overlaps.to_unsafe, @overlaps.size)
      if found > @overlaps.size
        @overlaps = Array(UInt64).new(found, 0_u64)
        found = GarnetBox2D.overlap(native, @proxy.to_unsafe, count, radius, category, mask, @overlaps.to_unsafe, @overlaps.size)
      end
      found = {found, @overlaps.size}.min
      found.times do |index|
        body = @shape_bodies[@overlaps.unsafe_fetch(index)]?
        next unless body
        # Report each body once even when several of its shapes overlap.
        duplicate = false
        index.times do |earlier|
          if @shape_bodies[@overlaps.unsafe_fetch(earlier)]? == body
            duplicate = true
            break
          end
        end
        yield body unless duplicate
      end
    end

    private def cast_translation(from : Vec2, direction : Vec2, distance : Number) : Vec2
      length = direction.length
      distance = distance.to_f32
      unless from.finite? && direction.finite? && length > 0 && distance.finite? && distance > 0
        raise ArgumentError.new("Expected a finite origin, nonzero direction and positive distance")
      end
      direction * (distance / length)
    end

    private def excluded(body : Body?) : UInt64
      body ? native_body(body).id : 0_u64
    end

    private def hit(shape : UInt64, values : StaticArray(Float32, 5), distance : Number) : Hit?
      if body = @shape_bodies[shape]?
        Hit.new(body, values[4] * distance.to_f32, Vec2.new(values[0], values[1]), Vec2.new(values[2], values[3]))
      end
    end

    private def read_events(native : UInt32, events : Array(Contact), *, sensor : Bool) : Nil
      events.clear
      pair = StaticArray(UInt64, 2).new(0_u64)
      {false, true}.each do |ending|
        GarnetBox2D.contacts(native, ending, sensor).times do |index|
          GarnetBox2D.contact(native, ending, sensor, index, pair.to_unsafe)
          a = @shape_bodies[pair[0]]? || @removed_shapes[pair[0]]?
          b = @shape_bodies[pair[1]]? || @removed_shapes[pair[1]]?
          if a && b
            events << Contact.new(ending ? ContactKind::End : ContactKind::Begin, a, b)
          end
        end
      end
    end

    # Releases the native world. Handles become stale. Repeated calls have no effect.
    def close : Nil
      check_owner
      native, @native = @native, 0_u32
      World.release(native) unless native == 0
      @bodies.clear
      @joints.clear
      @shape_bodies.clear
      @removed_shapes.clear
      @contacts.clear
      @triggers.clear
    end

    # Reports whether `#close` has run.
    def closed? : Bool
      @native == 0
    end

    # A leak backstop only: call `#close` instead. Finalizers run on whatever
    # thread allocates next, so this only queues the native release for the
    # owner thread's `Garnet::ReleaseQueue` (drained by the ECS schedule, or
    # by `Garnet::ReleaseQueue.drain_current`).
    def finalize
      native = @native
      return if native == 0
      @native = 0_u32
      # Capture the native id only, never `self`.
      Garnet::ReleaseQueue.for(@owner).enqueue { World.release(native) }
    end

    # :nodoc:
    def self.release(native : UInt32) : Nil
      GarnetBox2D.close(native)
      @@live.sub(1)
    end

    private def check_owner
      raise Error.new("Physics world used outside its owner thread") unless Thread.current == @owner
    end

    private def handle : UInt32
      check_owner
      raise Error.new("Physics world is closed") if @native == 0
      @native
    end

    private def native_body(body : Body) : NativeBody
      handle
      raise Error.new("Body belongs to a foreign physics world") unless body.world == @identity
      @bodies[body]? || raise Error.new("Body handle is stale")
    end

    private def read_pose(id : UInt64) : Pose
      values = StaticArray(Float32, 5).new(0_f32)
      GarnetBox2D.pose(id, values.to_unsafe)
      Pose.new(Vec2.new(values[0], values[1]), values[2], Vec2.new(values[3], values[4]))
    end
  end
end

require "./garnet-physics/task_system"
require "./garnet-physics/debug_draw"
