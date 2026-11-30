require "spec"
require "../src/garnet-physics"

private alias PhysicsWorld = Garnet::Physics::World
private alias Vec2 = Garnet::Math::Vec2

# Builds a small pyramid with a few circles dropped on it, steps it and
# returns every pose's raw bits after each step.
private def simulate(jobs : Garnet::Jobs?, steps = 240) : Array(UInt32)
  world = PhysicsWorld.new(jobs: jobs)
  bodies = [] of Garnet::Physics::Body
  world.box(:static, Vec2.new(0, 10), 60, 1)
  rows = 14
  rows.times do |row|
    (rows - row).times do |column|
      x = (column - (rows - row) / 2.0) * 1.05 + 0.5
      y = 9.0 - row * 1.0
      bodies << world.box(:dynamic, Vec2.new(x, y), 1, 1)
    end
  end
  8.times do |index|
    bodies << world.circle(:dynamic, 0.4, at: Vec2.new(-4 + index, -8 - index * 0.5))
  end
  bits = [] of UInt32
  steps.times do
    world.advance
    bodies.each do |body|
      pose = world.pose(body)
      bits << pose.position.x.unsafe_as(UInt32) << pose.position.y.unsafe_as(UInt32)
      bits << pose.angle.unsafe_as(UInt32)
      bits << pose.velocity.x.unsafe_as(UInt32) << pose.velocity.y.unsafe_as(UInt32)
    end
  end
  bits
ensure
  world.try &.close
end

describe Garnet::Physics::TaskSystem do
  it "steps bit-for-bit identically without tasks and with 0 or 4 job workers" do
    serial = simulate(nil)
    inline = Garnet::Jobs.new(0)
    parallel = Garnet::Jobs.new(4)
    begin
      (simulate(inline) == serial).should be_true
      (simulate(parallel) == serial).should be_true
      # Twice, so reused slots are exercised.
      (simulate(parallel) == serial).should be_true
    ensure
      inline.close
      parallel.close
    end
  end

  it "uses the pool's workers plus the stepping thread" do
    jobs = Garnet::Jobs.new(3)
    world = PhysicsWorld.new(jobs: jobs)
    world.jobs.should be(jobs)
    world.tasks.not_nil!.worker_count.should eq(jobs.worker_count + 1)
    PhysicsWorld.new.jobs.should be_nil
  ensure
    world.try &.close
    jobs.try &.close
  end

  it "keeps stepping inline after the pool closes" do
    jobs = Garnet::Jobs.new(2)
    expected = simulate(nil, 60)
    world_bits = begin
      jobs.close
      simulate(jobs, 60)
    end
    (world_bits == expected).should be_true
  end

  it "steps without allocating once warmed up" do
    jobs = Garnet::Jobs.new(3)
    world = PhysicsWorld.new(jobs: jobs)
    world.box(:static, Vec2.new(0, 10), 60, 1)
    10.times do |row|
      10.times { |column| world.box(:dynamic, Vec2.new(column * 1.1 - 5, 8.0 - row * 1.05), 1, 1) }
    end
    # Settle so contact transitions (which append to arrays) stop.
    300.times { world.advance }
    GC.collect
    before = GC.stats.total_bytes
    120.times { world.advance }
    (GC.stats.total_bytes - before).should be < 4096
  ensure
    world.try &.close
    jobs.try &.close
  end

  {% if flag?(:preview_mt) %}
    it "rejects pools larger than Box2D's worker limit" do
      jobs = Garnet::Jobs.new(Garnet::Physics::TaskSystem::MAX_WORKERS)
      expect_raises(ArgumentError, /at most 63/) { PhysicsWorld.new(jobs: jobs) }
    ensure
      jobs.try &.close
    end
  {% end %}
end
