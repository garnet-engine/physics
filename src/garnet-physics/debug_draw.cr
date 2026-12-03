module Garnet::Physics
  # A world-space wireframe line segment for physics debug overlays.
  record DebugLine, a : Vec2, b : Vec2, kind : BodyKind, sensor : Bool = false

  # A world-space circle wireframe for physics debug overlays.
  record DebugCircle, center : Vec2, radius : Float32, kind : BodyKind, sensor : Bool = false

  # A world-space joint anchor connection line for physics debug overlays.
  record DebugJointLine, a : Vec2, b : Vec2

  # Backend-independent 2D wireframe geometry snapshot of every body and joint in a `World`.
  struct DebugDrawing
    getter lines : Array(DebugLine)
    getter circles : Array(DebugCircle)
    getter joints : Array(DebugJointLine)

    def initialize(@lines = [] of DebugLine, @circles = [] of DebugCircle, @joints = [] of DebugJointLine)
    end

    def empty? : Bool
      @lines.empty? && @circles.empty? && @joints.empty?
    end
  end

  class World
    # Produces world-space wireframe lines, circles and joint links for every active body and joint.
    def debug_drawing : DebugDrawing
      handle
      lines = [] of DebugLine
      circles = [] of DebugCircle
      joints = [] of DebugJointLine

      @bodies.each_value do |info|
        body_pose = read_pose(info.id)
        info.descriptors.each do |shape|
          emit_shape_debug(shape, body_pose.position, body_pose.angle, info.kind, lines, circles)
        end
      end

      @joints.each_value do |entry|
        a_info = @bodies[entry.a]?
        b_info = @bodies[entry.b]?
        next unless a_info && b_info
        a_pose = read_pose(a_info.id)
        b_pose = read_pose(b_info.id)
        world_a = a_pose.position + entry.anchor_a.rotate(a_pose.angle)
        world_b = b_pose.position + entry.anchor_b.rotate(b_pose.angle)
        joints << DebugJointLine.new(world_a, world_b)
      end

      DebugDrawing.new(lines, circles, joints)
    end

    private def emit_shape_debug(shape : BoxShape, pos : Vec2, angle : Float32, kind : BodyKind,
                                 lines : Array(DebugLine), _circles : Array(DebugCircle)) : Nil
      hw, hh = shape.width * 0.5_f32, shape.height * 0.5_f32
      corners = {
        Vec2.new(-hw, -hh), Vec2.new(hw, -hh),
        Vec2.new(hw, hh), Vec2.new(-hw, hh),
      }.map { |corner| pos + (shape.offset + corner.rotate(shape.angle)).rotate(angle) }
      4.times { |i| lines << DebugLine.new(corners[i], corners[(i + 1) % 4], kind, shape.sensor?) }
    end

    private def emit_shape_debug(shape : CircleShape, pos : Vec2, angle : Float32, kind : BodyKind,
                                 _lines : Array(DebugLine), circles : Array(DebugCircle)) : Nil
      center = pos + shape.offset.rotate(angle)
      circles << DebugCircle.new(center, shape.radius, kind, shape.sensor?)
    end

    private def emit_shape_debug(shape : CapsuleShape, pos : Vec2, angle : Float32, kind : BodyKind,
                                 lines : Array(DebugLine), circles : Array(DebugCircle)) : Nil
      c1, c2 = shape.centers
      w1 = pos + c1.rotate(angle)
      w2 = pos + c2.rotate(angle)
      circles << DebugCircle.new(w1, shape.radius, kind, shape.sensor?)
      circles << DebugCircle.new(w2, shape.radius, kind, shape.sensor?)
      lines << DebugLine.new(w1, w2, kind, shape.sensor?)
    end

    private def emit_shape_debug(shape : PolygonShape, pos : Vec2, angle : Float32, kind : BodyKind,
                                 lines : Array(DebugLine), _circles : Array(DebugCircle)) : Nil
      pts = shape.points.map { |point| pos + point.rotate(angle) }
      pts.size.times { |i| lines << DebugLine.new(pts[i], pts[(i + 1) % pts.size], kind, shape.sensor?) }
    end
  end
end
