module Garnet::Physics
  # Runs Box2D's internal parallel work on a `Garnet::Jobs` pool.
  #
  # Created by `World.new(jobs: pool)`; games normally don't use it directly.
  # It implements Box2D's `enqueueTask`/`finishTask` interface
  # (`docs/threading.md`, "Box2D tasks"):
  #
  # - `workerCount` is `jobs.worker_count + 1`: the pool's workers plus the
  #   thread that steps the world. Box2D's `workerIndex` is
  #   `Jobs#worker_index`, which is unique among running tasks as long as one
  #   thread at a time steps worlds sharing the pool (the World thread).
  # - Each Box2D task is a preallocated `Slot` (a `Jobs::Task`) dispatched
  #   without allocating, so stepping adds no GC pressure.
  # - `finish` helps unclaimed work of every task still in flight, oldest
  #   first, then waits. Box2D's solver tasks spin on each other, and helping
  #   in enqueue order guarantees the coordinating solver task runs, so no
  #   ordering of worker pick-ups can deadlock.
  # - When the pool is closed, or every slot is busy, a task runs inline and
  #   `enqueue` returns NULL, which Box2D accepts.
  # - Nothing raises across the C boundary. A failure is stored and
  #   `World#advance` raises it as `Physics::Error` after the step.
  class TaskSystem
    # Box2D's `B2_MAX_WORKERS`.
    MAX_WORKERS = 64

    # Slots beyond `worker_count` for tasks in flight alongside the solver's
    # one-per-worker tasks (tree rebuild, island split, a narrow-phase or
    # finalize task) and for finished tasks whose queue entries workers have
    # not dropped yet. When every slot is busy a task runs inline.
    EXTRA_SLOTS = 64

    # One reusable Box2D task.
    # :nodoc:
    class Slot < Garnet::Jobs::Task
      property? claimed = false
      @function = Pointer(Void).null
      @context = Pointer(Void).null

      def initialize(@jobs : Garnet::Jobs)
      end

      def prepare(function : Void*, context : Void*) : Nil
        @function = function
        @context = context
      end

      def run(range : Range(Int32, Int32), chunk : Int32) : Nil
        TaskSystem.call(@function, range.begin, range.end, @jobs.worker_index, @context)
      end
    end

    # Returns the pool the work runs on.
    getter jobs : Garnet::Jobs
    # Returns Box2D's `workerCount`: the pool's workers plus the stepping thread.
    getter worker_count : Int32

    @slots : Array(Slot)
    # Indices of slots Box2D has been handed and not finished, oldest first.
    @active : Array(Int32)
    @error : Exception? = nil

    # Creates a task system over *jobs*. Raises `ArgumentError` if the pool
    # has more than `MAX_WORKERS - 1` workers.
    def initialize(@jobs : Garnet::Jobs)
      @worker_count = @jobs.worker_count + 1
      if @worker_count > MAX_WORKERS
        raise ArgumentError.new("Box2D supports at most #{MAX_WORKERS - 1} job workers, got #{@jobs.worker_count}")
      end
      capacity = @worker_count + EXTRA_SLOTS
      @slots = Array(Slot).new(capacity) { Slot.new(@jobs) }
      @active = Array(Int32).new(capacity)
    end

    # Returns and clears the first failure since the last call, if any.
    def take_error : Exception?
      error, @error = @error, nil
      error
    end

    # :nodoc:
    def self.enqueue_callback(task : Void*, count : Int32, min_range : Int32, task_context : Void*, user : Void*) : Void*
      Box(TaskSystem).unbox(user).enqueue(task, count, min_range, task_context)
    end

    # :nodoc:
    def self.finish_callback(user_task : Void*, user : Void*) : Nil
      Box(TaskSystem).unbox(user).finish(user_task)
    end

    # Calls a `b2TaskCallback`.
    # :nodoc:
    def self.call(function : Void*, start : Int32, finish : Int32, worker : Int32, context : Void*) : Nil
      Proc(Int32, Int32, UInt32, Void*, Nil).new(function, Pointer(Void).null).call(start, finish, worker.to_u32, context)
    end

    # Box2D's `enqueueTask`. Returns a slot handle, or NULL after running the
    # task to completion. Never raises.
    # :nodoc:
    def enqueue(task : Void*, count : Int32, min_range : Int32, task_context : Void*) : Void*
      index = free_slot
      if index.nil? || @jobs.closed?
        run_inline(task, count, task_context)
        return Pointer(Void).null
      end
      slot = @slots.unsafe_fetch(index)
      slot.prepare(task, task_context)
      # Split evenly over every worker, honouring Box2D's minimum range.
      share = (count + @worker_count - 1) // @worker_count
      @jobs.dispatch(slot, count, chunk_size: ::Math.max(::Math.max(min_range, share), 1))
      return Pointer(Void).null if slot.done?
      slot.claimed = true
      @active << index
      Pointer(Void).new((index + 1).to_u64)
    rescue ex
      @error ||= ex
      # dispatch raises before starting anything, so the task hasn't run.
      run_inline(task, count, task_context)
      Pointer(Void).null
    end

    # Box2D's `finishTask`: returns once the task has finished. Never raises.
    # :nodoc:
    def finish(user_task : Void*) : Nil
      index = user_task.address.to_i32 - 1
      slot = @slots.unsafe_fetch(index)
      help_active(slot)
      begin
        slot.wait
      rescue ex
        @error ||= ex
      end
      slot.claimed = false
      @active.delete(index)
    end

    # Runs unclaimed chunks of every in-flight task, oldest first, stopping
    # once *target* is done.
    private def help_active(target : Slot? = nil) : Nil
      @active.each do |index|
        break if target && target.done?
        slot = @slots.unsafe_fetch(index)
        slot.help if slot.unclaimed?
      end
    end

    private def run_inline(task : Void*, count : Int32, task_context : Void*) : Nil
      # Older tasks may be ones this task spins on (Box2D's solver), so make
      # sure they are running first.
      help_active
      TaskSystem.call(task, 0, count, @jobs.worker_index, task_context) if count > 0
    end

    private def free_slot : Int32?
      @slots.each_with_index do |slot, index|
        return index if !slot.claimed? && slot.idle?
      end
      nil
    end
  end
end
