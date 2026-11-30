require "spec"
require "../src/garnet-physics"

it "steps a compound body and a distance joint with explicit lifetime" do
  p2 = Garnet::Physics::Vec2
  world = Garnet::Physics::World.new
  anchor = world.box(:static, p2.new(0_f32, 0_f32), 0.25_f32, 0.25_f32)
  body = world.compound(:dynamic, p2.new(0_f32, 2_f32), [
    Garnet::Physics::BoxShape.new(0.5_f32, 0.5_f32, offset: p2.new(-1_f32, 0_f32)),
    Garnet::Physics::BoxShape.new(0.5_f32, 0.5_f32, offset: p2.new(1_f32, 0_f32)),
  ])
  joint = world.distance_joint(anchor, body, 2_f32)
  50.times { world.step }
  world.pose(body).position.y.should be_close(2_f32, 0.05_f32)
  world.remove_joint(joint)
  50.times { world.step }
  world.pose(body).position.y.should be > 3_f32
ensure
  world.try &.close
end
