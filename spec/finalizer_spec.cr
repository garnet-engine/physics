require "spec"
require "../src/garnet-physics"

private alias PhysicsWorld = Garnet::Physics::World
private alias Vec2 = Garnet::Math::Vec2

describe "Physics::World finalizer" do
  it "defers the native release to the owner thread's ReleaseQueue" do
    Garnet::ReleaseQueue.drain_current
    before = PhysicsWorld.live_count
    # Allocate in a helper so no stack slot keeps the worlds alive.
    make = ->{ 16.times { PhysicsWorld.new.box(:dynamic, Vec2.zero, 1, 1) }; nil }
    make.call
    PhysicsWorld.live_count.should eq(before + 16)
    # Finalizers run on the collecting thread, which isn't the owner.
    Thread.new("physics-collector") { 3.times { GC.collect } }.join
    PhysicsWorld.live_count.should eq(before + 16)
    pending = Garnet::ReleaseQueue.current.size
    pending.should be > 0
    Garnet::ReleaseQueue.drain_current.should eq(pending)
    PhysicsWorld.live_count.should eq(before + 16 - pending)
  end

  it "releases nothing more after an explicit close" do
    before = PhysicsWorld.live_count
    world = PhysicsWorld.new
    world.close
    PhysicsWorld.live_count.should eq(before)
    world.finalize
    Garnet::ReleaseQueue.current.size.should eq(0)
  end
end
