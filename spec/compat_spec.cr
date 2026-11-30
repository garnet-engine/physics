require "spec"
require "../src/garnet-physics"

# Exercises deprecated names kept for source compatibility.
it "keeps deprecated 2D physics names working" do
  world = Garnet::Physics::World.new
  begin
    body = world.box(:dynamic, Garnet::Physics::Vec2.zero, 1_f32, 1_f32, category: 1_u64, mask: UInt64::MAX)
    other = world.box(:dynamic, Garnet::Physics::Vec2.new(3_f32, 0_f32), 1_f32, 1_f32)
    frame = world.step
    frame.sequence.should eq(1_u64)
    contact = Garnet::Physics::Contact.new(:begin, body, other)
    {contact.a, contact.b}.should eq({body, other})
    contact.should eq(Garnet::Physics::Contact.new(body, other, true))
    joint = world.distance_joint(body, other, 3_f32)
    world.destroy_joint(joint)
    world.destroy(body)
    world.includes?(body).should be_false
  ensure
    world.close
  end
end
