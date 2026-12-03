require "spec"
require "../src/garnet-physics"

describe "Garnet::Physics joints and debug drawing" do
  it "simulates revolute, prismatic, weld, wheel and motor joints" do
    world = Garnet::Physics::World.new(Garnet::Physics::Vec2.new(0_f32, 9.81_f32))
    begin
      anchor = world.box(Garnet::Physics::BodyKind::Static, Garnet::Physics::Vec2.new(0_f32, 0_f32), 1_f32, 1_f32)

      # Revolute with motor rotates dynamic arm
      arm = world.box(Garnet::Physics::BodyKind::Dynamic, Garnet::Physics::Vec2.new(1_f32, 0_f32), 2_f32, 0.2_f32)
      rev = world.revolute_joint(anchor, arm, first_anchor: Garnet::Physics::Vec2.zero,
        second_anchor: Garnet::Physics::Vec2.new(-1_f32, 0_f32),
        enable_motor: true, max_motor_torque: 50_f32, motor_speed: 4_f32)

      # Prismatic constrains slider to X axis
      slider = world.box(Garnet::Physics::BodyKind::Dynamic, Garnet::Physics::Vec2.new(0_f32, 3_f32), 0.5_f32, 0.5_f32)
      pris = world.prismatic_joint(anchor, slider, Garnet::Physics::Vec2.new(1_f32, 0_f32),
        first_anchor: Garnet::Physics::Vec2.new(0_f32, 3_f32),
        enable_limit: true, lower_translation: -1_f32, upper_translation: 2_f32,
        enable_motor: true, max_motor_force: 40_f32, motor_speed: 3_f32)

      # Weld keeps welded body attached to anchor
      welded = world.box(Garnet::Physics::BodyKind::Dynamic, Garnet::Physics::Vec2.new(-3_f32, 0_f32), 0.5_f32, 0.5_f32)
      weld = world.weld_joint(anchor, welded, first_anchor: Garnet::Physics::Vec2.new(-3_f32, 0_f32))

      # Wheel joint connects wheel with suspension and drive motor
      wheel = world.circle(Garnet::Physics::BodyKind::Dynamic, 0.4_f32, at: Garnet::Physics::Vec2.new(4_f32, 1_f32))
      wj = world.wheel_joint(anchor, wheel, Garnet::Physics::Vec2.new(0_f32, 1_f32),
        first_anchor: Garnet::Physics::Vec2.new(4_f32, 1_f32),
        enable_motor: true, max_motor_torque: 20_f32, motor_speed: 6_f32)

      # Motor joint pulls body toward target offset
      follower = world.box(Garnet::Physics::BodyKind::Dynamic, Garnet::Physics::Vec2.new(0_f32, -4_f32), 0.5_f32, 0.5_f32)
      mj = world.motor_joint(anchor, follower, linear_offset: Garnet::Physics::Vec2.new(2_f32, -4_f32),
        max_force: 100_f32, max_torque: 20_f32)

      20.times { world.advance }

      world.pose(arm).angle.abs.should be > 0.1_f32
      world.position(slider).x.should be > 0.2_f32
      (world.position(slider).y - 3_f32).abs.should be < 0.1_f32
      (world.position(welded).y).abs.should be < 0.2_f32
      world.pose(wheel).angle.abs.should be > 0.1_f32
      world.position(follower).x.should be > 0.2_f32

      debug = world.debug_drawing
      debug.lines.size.should eq(20)  # 5 boxes * 4 edges
      debug.circles.size.should eq(1) # 1 wheel circle
      debug.joints.size.should eq(5)

      {rev, pris, weld, wj, mj}.each { |j| world.remove_joint(j) }
      world.debug_drawing.joints.should be_empty
    ensure
      world.close
    end
  end
end
