# Step-time benchmark for large Box2D stack scenes, with and without the
# `Garnet::Jobs` task system.
#
#   eval "$(scripts/garnet env --for physics/spec)"
#   crystal build --release physics/bench/stacks.cr -o stacks
#   crystal build --release -Dpreview_mt -Dexecution_context physics/bench/stacks.cr -o stacks-mt
#   ./stacks-mt --pyramids 12 --base 24 --tasks on
#
# Options: --pyramids N, --base B (boxes in a pyramid's bottom row),
# --tasks on|off, --workers K (pool size; default Jobs.default_worker_count),
# --steps S (timed), --warmup W, --runs R (repeat in fresh worlds).
#
# Each pyramid is one island that would fall asleep once it settles, so a
# zero impulse wakes one box per pyramid before every step; the timed region
# is `World#advance` only. Prints the median and p90 step time of each run
# and the median of the run medians.
require "../src/garnet-physics"

alias P = Garnet::Physics

pyramids = 12
base = 24
tasks = false
workers = Garnet::Jobs.default_worker_count
steps = 600
warmup = 120
runs = 3

args = ARGV.dup
until args.empty?
  flag = args.shift
  value = args.shift? || abort("missing value for #{flag}")
  case flag
  when "--pyramids" then pyramids = value.to_i
  when "--base"     then base = value.to_i
  when "--tasks"    then tasks = value == "on"
  when "--workers"  then workers = value.to_i
  when "--steps"    then steps = value.to_i
  when "--warmup"   then warmup = value.to_i
  when "--runs"     then runs = value.to_i
  else                   abort("unknown option #{flag}")
  end
end

bodies = pyramids * base * (base + 1) // 2
jobs = tasks ? Garnet::Jobs.new(workers) : nil
mode = {{ flag?(:execution_context) ? "mt-ec" : (flag?(:preview_mt) ? "mt-legacy" : "single") }}

def percentile(sorted : Array(Float64), fraction : Float64) : Float64
  sorted[((sorted.size - 1) * fraction).round.to_i]
end

medians = [] of Float64
runs.times do |run|
  world = P::World.new(jobs: jobs)
  width = base * 1.1 + 2
  world.box(:static, P::Vec2.new(0, 1), pyramids * width + 10, 2)
  wake = [] of P::Body
  pyramids.times do |pyramid|
    left = (pyramid - pyramids / 2.0) * width
    base.times do |row|
      (base - row).times do |column|
        x = left + (column + row * 0.5) * 1.05
        y = -0.5 - row * 1.0
        body = world.box(:dynamic, P::Vec2.new(x, y), 1, 1)
        wake << body if row == base - 1
      end
    end
  end
  samples = Array(Float64).new(steps)
  (warmup + steps).times do |index|
    wake.each { |body| world.impulse(body, P::Vec2.zero) }
    started = Time.instant
    world.advance
    elapsed = (Time.instant - started).total_milliseconds
    samples << elapsed if index >= warmup
  end
  world.close
  samples.sort!
  median = percentile(samples, 0.5)
  medians << median
  puts "run #{run + 1}: median #{median.round(3)} ms, p90 #{percentile(samples, 0.9).round(3)} ms"
end
medians.sort!
puts "mode=#{mode} tasks=#{tasks ? "on" : "off"} workers=#{jobs.try(&.worker_count) || 0} bodies=#{bodies} " \
     "steps=#{steps} median_of_medians_ms=#{percentile(medians, 0.5).round(3)}"
jobs.try &.close
