require "spec"
require "../src/garnet-physics"

it "publishes filtered trigger transitions without physically stopping the visitor" do
  world = Garnet::Physics::World.new(Garnet::Physics::Vec2.new(0_f32, 0_f32))
  origin = Garnet::Physics::Vec2.new(0_f32, 0_f32)
  outside = Garnet::Physics::Vec2.new(4_f32, 0_f32)
  sensor = world.box(:static, origin, 2_f32, 2_f32, sensor: true, mask: 2_u64)
  visitor = world.box(:dynamic, outside, 0.5_f32, 0.5_f32, category: 2_u64)
  world.box(:dynamic, origin, 0.5_f32, 0.5_f32, category: 4_u64, mask: 1_u64)
  world.step.triggers.should be_empty
  world.teleport(visitor, origin)
  frame = world.step
  frame.triggers.should eq([Garnet::Physics::Contact.new(:begin, sensor, visitor)])
  frame.contacts.should be_empty
  world.teleport(visitor, outside)
  world.step.triggers.should eq([Garnet::Physics::Contact.new(:end, sensor, visitor)])
ensure
  world.try &.close
end
