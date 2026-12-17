# -*- coding: utf-8 -*-
"""Road centre-line graph from a 2-D occupancy grid (SLAM /map or a saved F2 map), LiDAR only.

Pure standard library, Python 2.7 and 3.6+, no ROS, no numpy.

Pipeline: free cells -> distance to the nearest wall (exact Euclidean transform) -> keep the cells
where the car fits -> thin to a one-cell skeleton (Zhang-Suen) -> graph (nodes are junctions and
dead ends, edges are road pieces with a simplified polyline and the road half width along it).

What it is for:
  * plan_ahead(): the centre line in front of the car, taking the instructed branch at each junction
    ("left", "straight", "right"), with the upcoming corners and their angles;
  * locate(): where on the graph a pose is.

Cells that are occupied or unknown count as walls (an unknown block interior is a wall to this code).
A partial map gives a partial graph: the plan ends where the explored map ends (``dead_end``).
Known limits: depends on the map being right; thin gaps in a wall leak free space; widths come from
5 cm cells, so they are good to about one cell.
"""
from __future__ import division

import math

FREE_MAX = 35  # occupancy at or below this counts as free (same limit as runtime/smartcity_saved_map)
SQRT = math.sqrt
BIG = 1e20
LOOP_MIN_M = 1.0  # a loop that starts and ends at one node is only real if it is longer than this


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _edt_1d(f, n, out):
    """Felzenszwalb squared distance transform of one line. f: cost per cell, out: result list."""
    v = [0] * n
    z = [0.0] * (n + 1)
    k = 0
    z[0], z[1] = -BIG, BIG
    for q in range(1, n):
        while True:
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k])
            if s <= z[k]:
                k -= 1
            else:
                break
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = BIG
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        out[q] = (q - v[k]) * (q - v[k]) + f[v[k]]


def distance_to_wall_cells(free, width, height):
    """Distance, in cells, from each free cell to the nearest non-free cell. ``free`` is a bytearray
    (1 = free) of size width*height; cells outside the grid count as walls. Returns a list of floats
    (0 for walls) in the same layout."""
    w2, h2 = width + 2, height + 2
    grid = [[0.0] * w2 for _ in range(h2)]
    for r in range(height):
        row = grid[r + 1]
        for c in range(width):
            if free[r * width + c]:
                row[c + 1] = BIG
    line = [0.0] * max(w2, h2)
    for r in range(h2):
        _edt_1d(grid[r], w2, line)
        grid[r] = line[:w2]
    column = [0.0] * h2
    for c in range(w2):
        for r in range(h2):
            column[r] = grid[r][c]
        _edt_1d(column, h2, line)
        for r in range(h2):
            grid[r][c] = line[r]
    result = [0.0] * (width * height)
    for r in range(height):
        row = grid[r + 1]
        base = r * width
        for c in range(width):
            result[base + c] = SQRT(row[c + 1]) if free[base + c] else 0.0
    return result


def thin(mask, width, height):
    """Zhang-Suen thinning. mask: bytearray (1 = in) of width*height. Returns the set of padded indices
    (row+1)*(width+2)+(col+1) that remain."""
    w2 = width + 2
    img = bytearray((height + 2) * w2)
    for r in range(height):
        for c in range(width):
            if mask[r * width + c]:
                img[(r + 1) * w2 + c + 1] = 1
    offs = [-w2, -w2 + 1, 1, w2 + 1, w2, w2 - 1, -1, -w2 - 1]  # N NE E SE S SW W NW
    pixels = [i for i in range(len(img)) if img[i]]
    changed = True
    while changed:
        changed = False
        for step in (0, 1):
            remove = []
            for i in pixels:
                p = [img[i + o] for o in offs]
                count = sum(p)
                if count < 2 or count > 6:
                    continue
                if sum(1 for k in range(8) if p[k] == 0 and p[(k + 1) % 8] == 1) != 1:
                    continue
                if step == 0:
                    if p[0] * p[2] * p[4] or p[2] * p[4] * p[6]:
                        continue
                elif p[0] * p[2] * p[6] or p[0] * p[4] * p[6]:
                    continue
                remove.append(i)
            if remove:
                changed = True
                for i in remove:
                    img[i] = 0
                pixels = [i for i in pixels if img[i]]
    return set(pixels)


def _simplify(points, epsilon):
    """Douglas-Peucker; returns the kept indices."""
    if len(points) < 3:
        return list(range(len(points)))
    keep = {0, len(points) - 1}
    stack = [(0, len(points) - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = points[a]
        bx, by = points[b]
        length = math.hypot(bx - ax, by - ay)
        worst, at = 0.0, None
        for i in range(a + 1, b):
            px, py = points[i]
            if length < 1e-9:
                d = math.hypot(px - ax, py - ay)
            else:
                d = abs((px - ax) * (by - ay) - (py - ay) * (bx - ax)) / length
            if d > worst:
                worst, at = d, i
        if at is not None and worst > epsilon:
            keep.add(at)
            stack.extend(((a, at), (at, b)))
    return sorted(keep)


def _polyline_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


class Edge(object):
    def __init__(self, a, b, points, halves):
        self.a, self.b = a, b
        self.points, self.halves = points, halves
        self.length = _polyline_length(points)
        ordered = sorted(halves)
        self.half_median = ordered[len(ordered) // 2] if ordered else 0.0
        self.half_min = ordered[0] if ordered else 0.0


class RoadGraph(object):
    def __init__(self, nodes, edges, resolution):
        self.nodes = nodes  # id -> (x, y)
        self.edges = edges
        self.resolution = resolution

    def incident(self, node):
        """(edge index, forward) pairs that leave ``node``; forward means along a -> b."""
        found = []
        for index, edge in enumerate(self.edges):
            if edge.a == node:
                found.append((index, True))
            if edge.b == node and not (edge.a == node and edge.b == node):
                found.append((index, False))
        return found

    def summary(self):
        degree = {}
        for edge in self.edges:
            degree[edge.a] = degree.get(edge.a, 0) + 1
            degree[edge.b] = degree.get(edge.b, 0) + 1
        medians = sorted(edge.half_median for edge in self.edges)
        return {
            "nodes": len(self.nodes), "edges": len(self.edges),
            "junctions": sum(1 for n, d in degree.items() if d >= 3),
            "dead_ends": sum(1 for n, d in degree.items() if d == 1),
            "length_m": round(sum(edge.length for edge in self.edges), 2),
            "half_width_median_m": round(medians[len(medians) // 2], 3) if medians else None,
        }

    # ----- position on the graph -------------------------------------------------------------

    def locate(self, x, y, yaw=None, max_distance_m=0.8):
        """Nearest place on the graph: dict(edge, segment, forward, distance_m, point). With ``yaw`` the
        travel direction follows the car's heading; the heading also breaks ties between close edges."""
        best = None
        for index, edge in enumerate(self.edges):
            for s in range(len(edge.points) - 1):
                (ax, ay), (bx, by) = edge.points[s], edge.points[s + 1]
                dx, dy = bx - ax, by - ay
                span = dx * dx + dy * dy
                if span < 1e-12:
                    continue
                t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / span))
                px, py = ax + t * dx, ay + t * dy
                distance = math.hypot(x - px, y - py)
                if distance > max_distance_m:
                    continue
                forward, cost = True, distance
                if yaw is not None:
                    along = math.cos(yaw) * dx + math.sin(yaw) * dy
                    forward = along >= 0
                    cos = abs(along) / math.sqrt(span)
                    cost += 0.3 * (1.0 - cos)
                if best is None or cost < best[0]:
                    best = (cost, {"edge": index, "segment": s, "t": t, "forward": forward,
                                   "distance_m": distance, "point": (px, py)})
        return best[1] if best else None

    # ----- looking ahead ---------------------------------------------------------------------

    def _heading_out(self, points, span=0.35):
        """Direction of a polyline over its first ``span`` metres."""
        travelled = 0.0
        for a, b in zip(points, points[1:]):
            travelled += math.hypot(b[0] - a[0], b[1] - a[1])
            if travelled >= span:
                return math.atan2(b[1] - points[0][1], b[0] - points[0][0])
        return math.atan2(points[-1][1] - points[0][1], points[-1][0] - points[0][0])

    def plan_ahead(self, pose, turns=(), default_turn="straight", horizon_m=6.0, max_offset_m=0.8,
                   spacing_m=0.5, straight_deg=35.0):
        """The centre line from the car forward for ``horizon_m`` metres, or None if the car is off the graph.

        turns: instructions for the next junctions, each "left", "straight" or "right"; after they run out
        ``default_turn`` is used. Returns a dict with ``points`` (dense, starting on the centre line),
        ``length_m``, ``offset_m`` (car to centre line), ``junctions`` [{index, distance_m, wanted, queued, took,
        options_deg}], ``corners`` [{distance_m, angle_deg (+ left), half_width_m}], ``dead_end`` and
        ``half_width_m`` (the road piece the car is on).
        """
        x, y, yaw = pose
        where = self.locate(x, y, yaw, max_offset_m)
        if where is None:
            return None
        edge = self.edges[where["edge"]]
        raw, tags = [where["point"]], [None]
        if where["forward"]:
            tail = edge.points[where["segment"] + 1:]
        else:
            tail = list(reversed(edge.points[:where["segment"] + 1]))
        for p in tail:
            raw.append(p)
            tags.append(None)
        current, forward = where["edge"], where["forward"]
        node = edge.b if forward else edge.a
        wanted_queue = list(turns)
        junctions, dead_end, hops = [], False, 0
        while _polyline_length(raw) < horizon_m and hops < 40:
            hops += 1
            arrival = wrap(self._heading_out(raw[-8:][::-1]) + math.pi)  # heading of travel into the node
            options = []
            for index, fwd in self.incident(node):
                if index == current:
                    continue
                other = self.edges[index]
                points = other.points if fwd else list(reversed(other.points))
                heading = wrap(self._heading_out(points) - arrival)
                if abs(heading) > math.radians(150.0) and len(self.incident(node)) > 2:
                    continue  # that is the way back
                options.append((heading, index, fwd))
            if not options:
                dead_end = True
                break
            if len(options) == 1:
                choice = options[0]
                wanted = None
            else:
                queued = bool(wanted_queue)
                wanted = wanted_queue.pop(0) if queued else default_turn
                choice = self._pick(options, wanted, math.radians(straight_deg))
                junctions.append({"raw_index": len(raw) - 1, "wanted": wanted, "queued": queued,
                                  "took": self._classify(choice[0], math.radians(straight_deg)),
                                  "options_deg": sorted(round(math.degrees(o[0])) for o in options)})
                tags[-1] = "junction"
            _, current, forward = choice
            other = self.edges[current]
            points = other.points if forward else list(reversed(other.points))
            for p in points[1:]:
                raw.append(p)
                tags.append(None)
            node = other.b if forward else other.a
        # cut at the horizon
        raw, tags, cut = self._cut(raw, tags, horizon_m)
        dead_end = dead_end and not cut
        dense, dense_tags = self._densify(raw, tags, spacing_m)
        distances = [0.0]
        for a, b in zip(dense, dense[1:]):
            distances.append(distances[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        found = []
        for index, tag in enumerate(dense_tags):
            if tag == "junction":
                found.append(index)
        out_junctions = []
        for info, dense_index in zip(junctions, found):
            out_junctions.append({"index": dense_index, "distance_m": round(distances[dense_index], 3),
                                  "wanted": info["wanted"], "queued": info["queued"], "took": info["took"],
                                  "options_deg": info["options_deg"]})
        return {"points": dense, "length_m": distances[-1], "offset_m": where["distance_m"],
                "junctions": out_junctions, "corners": self._corners(raw, edge.half_median),
                "dead_end": dead_end, "half_width_m": edge.half_median, "edge": where["edge"]}

    def _classify(self, heading, straight):
        if abs(heading) <= straight:
            return "straight"
        return "left" if heading > 0 else "right"

    def _pick(self, options, wanted, straight):
        same = [o for o in options if self._classify(o[0], straight) == wanted]
        if same:
            target = {"left": math.pi / 2, "right": -math.pi / 2}.get(wanted, 0.0)
            return min(same, key=lambda o: abs(o[0] - target))
        return min(options, key=lambda o: abs(o[0]))

    def _cut(self, raw, tags, horizon):
        total, out, out_tags = 0.0, [raw[0]], [tags[0]]
        for i in range(1, len(raw)):
            step = math.hypot(raw[i][0] - raw[i - 1][0], raw[i][1] - raw[i - 1][1])
            if total + step >= horizon and step > 1e-9:
                keep = (horizon - total) / step
                out.append((raw[i - 1][0] + keep * (raw[i][0] - raw[i - 1][0]),
                            raw[i - 1][1] + keep * (raw[i][1] - raw[i - 1][1])))
                out_tags.append(None)
                return out, out_tags, True
            total += step
            out.append(raw[i])
            out_tags.append(tags[i])
        return out, out_tags, False

    def _densify(self, raw, tags, spacing):
        dense, dense_tags = [raw[0]], [tags[0]]
        for i in range(1, len(raw)):
            (ax, ay), (bx, by) = raw[i - 1], raw[i]
            length = math.hypot(bx - ax, by - ay)
            pieces = int(length // spacing)
            for k in range(1, pieces + 1):
                if length - k * spacing < spacing * 0.4:
                    break
                dense.append((ax + (bx - ax) * k * spacing / length, ay + (by - ay) * k * spacing / length))
                dense_tags.append(None)
            if length > 1e-6:
                dense.append((bx, by))
                dense_tags.append(tags[i])
            elif tags[i]:
                dense_tags[-1] = tags[i]
        return dense, dense_tags

    def _corners(self, raw, half_width, min_deg=20.0, merge_m=0.6):
        """Corners along ``raw``: turn angles of nearby vertices are summed (a rounded corner is two vertices)."""
        vertices, along = [], 0.0
        for i in range(1, len(raw) - 1):
            along += math.hypot(raw[i][0] - raw[i - 1][0], raw[i][1] - raw[i - 1][1])
            a = math.atan2(raw[i][1] - raw[i - 1][1], raw[i][0] - raw[i - 1][0])
            b = math.atan2(raw[i + 1][1] - raw[i][1], raw[i + 1][0] - raw[i][0])
            if math.hypot(raw[i][0] - raw[i - 1][0], raw[i][1] - raw[i - 1][1]) < 0.02:
                continue
            vertices.append((along, wrap(b - a)))
        corners, group = [], []
        for item in vertices + [(1e9, 0.0)]:
            if group and item[0] - group[-1][0] > merge_m:
                total = sum(turn for _, turn in group)
                if abs(math.degrees(total)) >= min_deg:
                    corners.append({"distance_m": round(group[0][0], 3), "angle_deg": round(math.degrees(total), 1),
                                    "half_width_m": round(half_width, 3)})
                group = []
            group.append(item)
        return corners


# ----- building ---------------------------------------------------------------------------------

def _cell_to_world(origin, resolution, row, col):
    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    u, v = (col + 0.5) * resolution, (row + 0.5) * resolution
    return ox + c * u - s * v, oy + s * u + c * v


def build_graph(cells, width, height, resolution, origin=(0.0, 0.0, 0.0), min_clear_m=0.12,
                spur_m=0.30, simplify_m=0.08):
    """Graph of the road centre lines in an occupancy grid.

    cells: indexable of width*height occupancy values (0-100 probability, negative or above FREE_MAX is
    not free: -1 and 255 are 'unknown'). min_clear_m: only cells at least this far from a wall count
    (the car has to fit). spur_m: dead-end branches shorter than this are noise and are dropped.
    """
    free = bytearray(width * height)
    for i in range(width * height):
        v = cells[i]
        free[i] = 1 if 0 <= v <= FREE_MAX else 0
    dist = distance_to_wall_cells(free, width, height)
    mask = bytearray(width * height)
    need = min_clear_m / resolution
    for i in range(width * height):
        mask[i] = 1 if free[i] and dist[i] >= need else 0
    skeleton = thin(mask, width, height)
    w2 = width + 2
    offs = [-w2, -w2 + 1, 1, w2 + 1, w2, w2 - 1, -1, -w2 - 1]
    nb = {}
    for p in skeleton:
        nb[p] = [p + o for o in offs if (p + o) in skeleton]

    candidates = set(p for p in skeleton if len(nb[p]) >= 3)
    node_of, clusters, seen_candidate = {}, [], set()
    for p in sorted(candidates):
        if p in seen_candidate:
            continue
        group, stack = [], [p]
        seen_candidate.add(p)
        while stack:
            q = stack.pop()
            group.append(q)
            for r in nb[q]:
                if r in candidates and r not in seen_candidate:
                    seen_candidate.add(r)
                    stack.append(r)
        # A junction has three or more separate ways out; a bend or a thick spot has two.
        ways = [r for q in group for r in nb[q] if r not in group_set(group)]
        if _components(ways, nb) >= 3:
            for q in group:
                node_of[q] = len(clusters)
            clusters.append(group)
    junction = set(node_of)

    def pixel_world(p):
        return _cell_to_world(origin, resolution, p // w2 - 1, p % w2 - 1)

    def pixel_half(p):
        return max(0.0, dist[(p // w2 - 1) * width + (p % w2 - 1)] * resolution - resolution / 2.0)

    node_xy = {}
    for index, group in enumerate(clusters):
        pts = [pixel_world(p) for p in group]
        node_xy[index] = (sum(x for x, _ in pts) / len(pts), sum(y for _, y in pts) / len(pts))
    raw_edges, seen, covered = [], set(), set()

    def new_endpoint(p):
        node_of[p] = len(node_xy)
        node_xy[node_of[p]] = pixel_world(p)
        return node_of[p]

    def walk(start, first):
        chain, here = [start, first], {start, first}
        prev, cur = start, first
        while cur not in node_of:
            options = [q for q in nb[cur] if q != prev and q not in here]
            if not options:
                break
            apart = [q for q in options if q not in nb[prev]]
            nxt = (apart or options)[0]
            chain.append(nxt)
            here.add(nxt)
            prev, cur = cur, nxt
        return chain

    def add_edge(start, first):
        chain = walk(start, first)
        end = chain[-1]
        a = node_of[start]
        b = node_of[end] if end in node_of else new_endpoint(end)
        seen.add((start, first))
        if len(chain) >= 2:
            seen.add((end, chain[-2]))
        covered.update(chain)
        raw_edges.append((a, b, chain))

    for p in sorted(junction):
        for q in nb[p]:
            if q in junction and node_of[q] == node_of[p]:
                continue
            if (p, q) not in seen:
                add_edge(p, q)
    # a road with no junction at all (a plain ring or a lone strip)
    for p in sorted(skeleton):
        if p in covered:
            continue
        ends = [q for q in nb[p] if len(nb[q]) == 1]
        start = p
        if not ends and len(nb[p]) > 1:
            node_of[p] = len(node_xy)
            node_xy[node_of[p]] = pixel_world(p)
        elif len(nb[p]) == 1:
            node_of[p] = len(node_xy)
            node_xy[node_of[p]] = pixel_world(p)
        else:
            continue
        for q in nb[start]:
            if (start, q) not in seen:
                add_edge(start, q)
                break
    edges = []
    for a, b, chain in raw_edges:
        pts = [pixel_world(p) for p in chain]
        halves = [pixel_half(p) for p in chain]
        pts[0], pts[-1] = node_xy[a], node_xy[b]
        edges.append([a, b, pts, halves])
    edges = _prune(edges, spur_m)
    out = []
    for a, b, pts, halves in edges:
        keep = _simplify(pts, simplify_m)
        margin = len(halves) // 5  # the ends of a piece lie in the widening of a junction
        out.append(Edge(a, b, [pts[i] for i in keep], halves[margin:len(halves) - margin] or halves))
    used = set()
    for edge in out:
        used.update((edge.a, edge.b))
    return RoadGraph(dict((n, xy) for n, xy in node_xy.items() if n in used), out, resolution)


def group_set(group):
    return set(group)


def _components(pixels, nb):
    """Number of 8-connected groups among ``pixels``."""
    pixels = set(pixels)
    count = 0
    while pixels:
        count += 1
        stack = [pixels.pop()]
        while stack:
            q = stack.pop()
            for r in nb[q]:
                if r in pixels:
                    pixels.discard(r)
                    stack.append(r)
    return count


def _degree(edges):
    degree = {}
    for a, b, _, _ in edges:
        degree[a] = degree.get(a, 0) + 1
        degree[b] = degree.get(b, 0) + 1
    return degree


def _prune(edges, spur_m):
    """Drop short dead-end spurs, then join the two pieces left at a node that has become a plain bend."""
    changed = True
    while changed:
        changed = False
        for edge in edges:
            a, b, pts, _ = edge
            length = _polyline_length(pts)
            twin = next((e for e in edges if e is not edge and set((e[0], e[1])) == set((a, b)) and a != b and
                         abs(_polyline_length(e[2]) - length) <= max(0.15, 0.25 * length)), None)
            if twin is not None or (a == b and length < LOOP_MIN_M):
                edges.remove(edge)  # a parallel copy left by thick skeleton, or a tiny loop
                changed = True
                break
        if changed:
            continue
        degree = _degree(edges)
        for edge in edges:
            a, b, pts, _ = edge
            if a != b and _polyline_length(pts) < spur_m and (
                    (degree[a] == 1 and degree[b] >= 3) or (degree[b] == 1 and degree[a] >= 3)):
                edges.remove(edge)
                changed = True
                break
        if changed:
            continue
        degree = _degree(edges)
        for node, count in degree.items():
            if count != 2:
                continue
            pair = [e for e in edges if e[0] == node or e[1] == node]
            if len(pair) != 2 or pair[0] is pair[1] or any(e[0] == e[1] for e in pair):
                continue
            first, second = pair
            if first[1] != node:  # make `first` end at node
                first = [first[1], first[0], first[2][::-1], first[3][::-1]]
            if second[0] != node:  # make `second` start at node
                second = [second[1], second[0], second[2][::-1], second[3][::-1]]
            merged = [first[0], second[1], first[2] + second[2][1:], first[3] + second[3][1:]]
            edges[:] = [e for e in edges if e is not pair[0] and e is not pair[1]] + [merged]
            changed = True
            break
    return [list(e) for e in edges]
