require "spec"
require "../src/garnet-physics"

private alias P = Garnet::Physics

private def with_world(gravity = P::Vec2.zero, &)
  world = P::World.new(gravity: gravity)
  begin
    yield world
  ensure
    world.close
  end
end

describe Garnet::Physics::World do
  it "simulates circles, capsules and convex polygons resting on a floor" do
    with_world(P::World::DEFAULT_GRAVITY) do |world|
      world.box(:static, half: P::Vec2.new(20_f32, 0.5_f32), at: P::Vec2.new(0_f32, 5_f32))
      ball = world.circle(:dynamic, 0.5, at: P::Vec2.new(-4_f32, 0_f32))
      pill = world.capsule(:dynamic, 0.5, 0.25, at: P::Vec2.new(0_f32, 0_f32))
      wedge = world.polygon(:dynamic, [P::Vec2.new(-0.5_f32, 0.5_f32), P::Vec2.new(0.5_f32, 0.5_f32), P::Vec2.new(0_f32, -0.5_f32)],
        at: P::Vec2.new(4_f32, 0_f32))
      240.times { world.advance }
      world.position(ball).y.should be_close(4_f32, 0.05_f32)
      world.position(pill).y.should be_close(3.75_f32, 0.3_f32)
      world.position(wedge).y.should be < 4.6_f32
      world.tick.should eq(240_u64)
    end
  end

  it "builds compound bodies from mixed shapes" do
    with_world do |world|
      body = world.compound(:dynamic, [
        P::BoxShape.new(1, 1).as(P::Shape),
        P::CircleShape.new(0.5, offset: P::Vec2.new(2_f32, 0_f32)),
        P::CapsuleShape.new(0.5, 0.2, offset: P::Vec2.new(-2_f32, 0_f32), angle: Math::PI / 2),
      ], at: P::Vec2.new(1_f32, 2_f32))
      world.position(body).should eq(P::Vec2.new(1_f32, 2_f32))
      world.overlap(P::CircleShape.new(0.1), at: P::Vec2.new(3.2_f32, 2_f32)).should eq([body])
    end
  end

  it "rejects degenerate polygons and invalid collision bits" do
    with_world do |world|
      collinear = [P::Vec2.new(0_f32, 0_f32), P::Vec2.new(1_f32, 0_f32), P::Vec2.new(2_f32, 0_f32)]
      expect_raises(ArgumentError) { world.polygon(:static, collinear) }
      expect_raises(ArgumentError) { world.polygon(:static, collinear[0, 2]) }
      expect_raises(ArgumentError, "UInt32") { world.circle(:static, 1, category: 1_u64 << 40) }
      P.bits(UInt64::MAX).should eq(P::ALL_BITS)
    end
  end

  it "casts rays and shapes against the closest non-sensor, unexcluded body" do
    with_world do |world|
      near = world.box(:static, half: P::Vec2.new(0.5_f32, 0.5_f32), at: P::Vec2.new(5_f32, 0_f32))
      far = world.box(:static, half: P::Vec2.new(0.5_f32, 0.5_f32), at: P::Vec2.new(10_f32, 0_f32), category: 2)
      world.circle(:static, 0.5, at: P::Vec2.new(2_f32, 0_f32), sensor: true)
      right = P::Vec2.new(1_f32, 0_f32)
      hit = world.raycast(P::Vec2.zero, right, 20).not_nil!
      hit.body.should eq(near)
      hit.distance.should be_close(4.5_f32, 1e-3_f32)
      hit.point.x.should be_close(4.5_f32, 1e-3_f32)
      hit.normal.x.should be_close(-1_f32, 1e-3_f32)
      world.raycast(P::Vec2.zero, right, 20, exclude: near).not_nil!.body.should eq(far)
      world.raycast(P::Vec2.zero, right, 20, mask: 2).not_nil!.body.should eq(far)
      world.raycast(P::Vec2.zero, right, 3).should be_nil

      sweep = world.circlecast(P::Vec2.zero, 0.5, right, 20).not_nil!
      sweep.body.should eq(near)
      sweep.distance.should be_close(4_f32, 1e-2_f32)
      box = world.shapecast(P::BoxShape.new(1, 1), right, 20, at: P::Vec2.new(0_f32, 0.9_f32)).not_nil!
      box.body.should eq(near)
      world.shapecast(P::BoxShape.new(1, 1), right, 20, at: P::Vec2.new(0_f32, 2_f32)).should be_nil
    end
  end

  it "reports overlapping bodies once and skips sensors" do
    with_world do |world|
      a = world.compound(:static, [P::BoxShape.new(1, 1).as(P::Shape), P::BoxShape.new(1, 1, P::Vec2.new(0.5_f32, 0_f32))])
      b = world.circle(:static, 0.5, at: P::Vec2.new(1_f32, 0_f32))
      world.circle(:static, 2, sensor: true)
      world.circle(:static, 0.5, at: P::Vec2.new(9_f32, 0_f32))
      found = world.overlap(P::BoxShape.new(2, 2))
      found.size.should eq(2)
      found.should contain(a)
      found.should contain(b)
      world.overlap(P::CircleShape.new(0.2), at: P::Vec2.new(5_f32, 5_f32)).should be_empty
    end
  end

  it "exposes the same step, contact and removal shape as the 3D world" do
    with_world(P::World::DEFAULT_GRAVITY) do |world|
      floor = world.box(:static, half: P::Vec2.new(5_f32, 0.5_f32), at: P::Vec2.new(0_f32, 2_f32))
      ball = world.circle(:dynamic, 0.5)
      began = false
      60.times do
        world.advance
        world.each_contact { |contact| began ||= contact.began? && contact.involves?(floor) && contact.involves?(ball) }
      end
      began.should be_true
      frame = world.step
      frame.tick.should eq(world.tick)
      world.remove(ball)
      world.includes?(ball).should be_false
      world.step.contacts.any? { |contact| contact.ended? && contact.involves?(ball) }.should be_true
      expect_raises(P::Error, "stale") { world.pose(ball) }
      P::Error.new("x").should be_a(Garnet::Error)
    end
  end
end

describe "Garnet::Physics::Vec2" do
  it "is the engine vector type" do
    Garnet::Physics::Vec2.should eq(Garnet::Math::Vec2)
    (Garnet::Physics::Vec2.new(1, 2) * 2).should eq(Garnet::Math::Vec2.new(2, 4))
  end
end
