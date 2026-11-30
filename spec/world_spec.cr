require "spec"
require "../src/garnet-physics"

alias GP = Garnet::Physics

it "publishes stable fixed-step poses and copied begin contacts" do
  world = GP::World.new(gravity: GP::Vec2.new(0_f32, 10_f32))
  begin
    ground = world.box(GP::BodyKind::Static, GP::Vec2.new(0_f32, 5_f32), 10_f32, 1_f32)
    body = world.box(GP::BodyKind::Dynamic, GP::Vec2.new(0_f32, 0_f32), 1_f32, 1_f32)
    first = world.step
    contacts = [] of GP::Contact
    119.times { contacts.concat(world.step.contacts) }
    world.pose(body).position.y.should be_close(4_f32, 0.1_f32)
    first.pose(body).position.y.should be < 1_f32
    first.tick.should eq(1_u64)
    contacts.any? { |event| event.kind.begin? && {event.first, event.second}.includes?(ground) && {event.first, event.second}.includes?(body) }.should be_true
    world.remove(body)
    another = world.box(GP::BodyKind::Dynamic, GP::Vec2.new(0_f32, 1_f32), 1_f32, 1_f32)
    another.should_not eq(body)
    expect_raises(GP::Error, "stale") { world.pose(body) }
    first.pose(body).position.y.should be < 1_f32
  ensure
    world.close
  end
end

it "supports impulse commands and rejects foreign bodies" do
  a = GP::World.new(gravity: GP::Vec2.new(0_f32, 0_f32))
  b = GP::World.new
  begin
    body = a.box(GP::BodyKind::Dynamic, GP::Vec2.new(0_f32, 0_f32), 1_f32, 1_f32)
    expect_raises(GP::Error, "foreign") { b.impulse(body, GP::Vec2.new(4_f32, 0_f32)) }
    a.impulse(body, GP::Vec2.new(4_f32, 0_f32))
    a.step.pose(body).position.x.should be > 0_f32
    a.close
    expect_raises(GP::Error, "closed") { a.step }
  ensure
    a.close
    b.close
  end
end
