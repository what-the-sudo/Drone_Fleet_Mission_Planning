"use strict";
const API_BASE = "https://drone-fleet-mission-planning.onrender.com/";
const $ = id => document.getElementById(id);
const ctx = $("grid").getContext("2d");

// =============================================
// GRID CONFIGURATION
// =============================================

const X = n => n % 20;
const Y = n => Math.floor(n / 20);
const xy = n => X(n) + "," + Y(n);

const neighbors = Array.from({ length: 400 }, (_, n) =>
    [n + 1, n - 1, n + 20, n - 20].filter(
        m => m >= 0 &&
             m < 400 &&
             Math.abs(X(n) - X(m)) <= 1
    )
);

const MAX_HORIZON = 160;

const colors = [
    "#56eaca",
    "#63baff",
    "#caa0ff",
    "#ffd172"
];

const priority = [
    "",
    "#92b7ea",
    "#ffc264",
    "#ff7067"
];

const sensor = p => p === 3 ? "Thermal" : "Camera";

let previous;
let focusCell;
let drones;
let tasks;
let noFly;
let plans;
let active = 1;
let mode = 0;
let t = 0;
let timer;
let serial;

const current = () => plans[active];

const at = (path, k) =>
    path[Math.min(k, path.length - 1)];

// =============================================
// ACTIVITY LOG
// =============================================

function log(msg, warn = false) {
    const item = document.createElement("div");

    item.className = warn ? "warn" : "";

    item.innerHTML =
        "<time>" +
        new Date().toLocaleTimeString("en-GB") +
        "</time>" +
        msg;

    $("log").prepend(item);

    if ($("log").children.length > 300) {
        $("log").lastChild.remove();
    }
}

// =============================================
// TASK CREATION
// =============================================

function add(n, p) {
    tasks.push({
        n,
        p,
        id: "T" + String(++serial).padStart(2, "0"),
        sensor: sensor(p)
    });
}

// =============================================
// INITIALIZE / RESET MISSION
// =============================================

function reset() {
    previous = null;
    focusCell = null;
    plans = null;
    t = 0;

    const scenario = $("preset").selectedIndex;

    drones = [182, 49, 357, 323].map((n, i) => ({
        n,
        id: "UAV 0" + (i + 1),
        sensor: i % 2 ? "Camera" : "Thermal",
        speed: [3, 2, 2, 4][i],
        range: [65, 54, 48, 60][i],

        battery: (
            scenario >= 2
                ? [8, 6, 15, 4]
                : [54, 43, 36, 51]
        )[i],

        color: colors[i]
    }));

    serial = 0;
    tasks = [];
    noFly = new Set();

    // Default no-fly zones

    const zones = [
        [3, 3, 3, 2],
        [4, 5, 2, 2],
        [13, 4, 4, 2],
        [15, 6, 2, 2],
        [5, 13, 2, 4],
        [6, 16, 3, 2],
        [12, 12, 2, 2]
    ];

    for (const [x, y, w, h] of zones) {
        for (let j = y; j < y + h; j++) {
            for (let i = x; i < x + w; i++) {
                noFly.add(j * 20 + i);
            }
        }
    }

    // Heavy No-Fly Zones scenario

    if (scenario === 1) {
        for (let i = 0; i < 20; i++) {
            if (i !== 11 && i !== 7) {
                noFly.add(i * 20 + 8);
            }

            if (i !== 3 && i !== 16) {
                noFly.add(220 + i);
            }
        }
    }

    // Initial mission tasks

    [
        [194, 3],
        [289, 2],
        [317, 3],
        [385, 2],
        [398, 1],
        [19, 3],
        [372, 1],
        [257, 2]
    ].forEach(a => add(...a));

    if (scenario === 1) {
        noFly.add(194);
    }

    // Blocked Flood Corridor scenario
    // Recreates the low-battery screenshot.

    if (scenario === 3) {
        drones[3].battery = 1;

        for (const n of [109, 186, 210, 362, 383]) {
            add(n, 2);
        }

        for (const n of [
            87, 88, 89, 90, 187,
            210, 322, 342, 344
        ]) {
            noFly.add(n);
        }

        for (let x = 2; x <= 7; x++) {
            noFly.add(160 + x);
            noFly.add(200 + x);
        }
    }

    $("log").replaceChildren();

    log($("preset").value + " loaded");

    replan();

    if (scenario >= 2) {
        log(
            "Low battery alert · All four drones below 35%",
            true
        );
    }
}

// =============================================
// REVERSE BFS DISTANCE CALCULATION
// =============================================

// Calculates shortest static distances while
// respecting every no-fly zone.

function distances(goal) {
    const d = new Float64Array(400).fill(Infinity);

    // A task inside an NFZ is always unreachable.

    if (noFly.has(goal)) {
        return d;
    }

    const q = [goal];

    d[goal] = 0;

    for (const n of q) {
        for (const m of neighbors[n]) {
            if (!noFly.has(m) && !isFinite(d[m])) {
                d[m] = d[n] + 1;
                q.push(m);
            }
        }
    }

    return d;
}

// =============================================
// MAIN MISSION PLANNER
// =============================================

function solve(smart) {
    const start = performance.now();

    const vertexReserved = new Set();
    const edgeReserved = new Set();

    const last = new Int16Array(400).fill(-1);

    const vertex = (n, k) => xy(n) + "," + k;

    const edge = (a, b, k) =>
        xy(a) + "->" + xy(b) + "," + k;

    // Reserve one grid cell at a particular time.

    function reserve(n, k) {
        vertexReserved.add(vertex(n, k));

        last[n] = Math.max(last[n], k);
    }

    // Reserve a parked drone's position for
    // every remaining planning time step.

    function park(n, k) {
        for (; k <= MAX_HORIZON; k++) {
            reserve(n, k);
        }
    }

    // Initially reserve all drone launch positions.

    if (smart) {
        for (const d of drones) {
            park(d.n, 0);
        }
    }

    // =========================================
    // A* / SPACE-TIME A* ROUTING
    // =========================================

    function aStar(from, job, time, budget) {
        const stationary = smart
            ? Math.max(...paths.map(p => p.length - 1))
            : 0;

        // Once other drones have parked,
        // redundant later states can be discarded.

        const settled = new Map();

        const limit = smart
            ? MAX_HORIZON - time
            : 399;

        const buckets = [];
        const best = new Map();

        let f = job.dist[from];

        function push(n, g, cost, parent) {
            const score = g + job.dist[n];

            // Smart planner uses cell and time.
            // Baseline uses only the grid cell.

            const key = smart ? 400 * g + n : n;
            const value = smart ? cost : g;

            if (smart && time + g >= stationary) {
                if (settled.get(n) <= cost) {
                    return;
                }

                settled.set(n, cost);
            }

            if (
                score > limit ||
                cost + job.dist[n] > budget ||
                best.get(key) <= value
            ) {
                return;
            }

            best.set(key, value);

            (buckets[score] ??= []).push({
                n,
                g,
                cost,
                parent,
                key,
                value
            });
        }

        push(from, 0, 0, null);

        for (; f <= limit; f++) {
            while (buckets[f]?.length) {
                let node = buckets[f].pop();

                const {
                    n,
                    g,
                    cost,
                    key,
                    value
                } = node;

                const k = time + g;

                if (best.get(key) !== value) {
                    continue;
                }

                // Ensure the destination can safely
                // remain occupied after arrival.

                if (
                    n === job.n &&
                    (!smart || last[n] < k)
                ) {
                    const path = [];

                    while (node.parent) {
                        path.push(node.n);
                        node = node.parent;
                    }

                    return {
                        path: path.reverse(),
                        cost
                    };
                }

                if (g === limit) {
                    continue;
                }

                // Smart planner allows hovering.

                const moves = smart
                    ? [...neighbors[n], n]
                    : neighbors[n];

                for (const m of moves) {
                    // HARD CONSTRAINT:
                    // Never enter a no-fly zone,
                    // including destination cells.

                    if (noFly.has(m)) {
                        continue;
                    }

                    // Prevent vertex collisions and
                    // head-on edge swaps.

                    if (
                        smart &&
                        (
                            vertexReserved.has(
                                vertex(m, k + 1)
                            ) ||
                            edgeReserved.has(
                                edge(m, n, k + 1)
                            )
                        )
                    ) {
                        continue;
                    }

                    push(
                        m,
                        g + 1,
                        cost + (m !== n),
                        node
                    );
                }
            }
        }
    }

    // =========================================
    // TASK ASSIGNMENT
    // =========================================

    const paths = drones.map(d => [d.n]);

    const remaining = new Set(
        tasks.filter(j => !j.done && !j.blocked)
    );

    const assigned = new Map();

    const order = new Set(
        drones.map((_, i) => i)
    );

    function bids(i, budget) {
        const d = drones[i];
        const from = paths[i].at(-1);

        return [...remaining]
            .filter(j =>
                j.dist[from] <= budget &&
                isFinite(j.dist[from]) &&
                (!smart || j.sensor === d.sensor)
            )
            .map(j => ({
                i,
                j,

                score: smart
                    ? 100 * j.p
                        - j.dist[from] * (1 + 2 / d.speed)
                        + budget * 0.05
                    : -j.dist[from]
            }))
            .sort((a, b) => b.score - a.score);
    }

    const capacity = d =>
        smart
            ? Math.min(d.battery, d.range)
            : Infinity;

    // =========================================
    // BASELINE GREEDY PLANNER
    // =========================================

    if (!smart) {
        while (remaining.size) {
            for (const i of order) {
                const choice = bids(i, Infinity)[0];

                if (!choice) {
                    continue;
                }

                const j = choice.j;
                const path = paths[i];

                const result = aStar(
                    path.at(-1),
                    j,
                    0,
                    Infinity
                );

                path.push(...result.path);

                assigned.set(j, i);

                remaining.delete(j);
            }
        }
    }

    // =========================================
    // SMART MULTI-OBJECTIVE PLANNER
    // =========================================

    const budgets = drones.map(capacity);

    while (smart && remaining.size) {
        const choices = [];

        for (const i of order) {
            const d = drones[i];
            const path = paths[i];

            for (const { j } of bids(i, budgets[i])) {
                const dist = j.dist[path.at(-1)];

                // Count other capable drones.

                const alternatives = drones.filter(
                    (other, k) =>
                        other.sensor === j.sensor &&
                        j.dist[paths[k].at(-1)] <= budgets[k]
                ).length;

                // Multi-objective assignment scoring.
                //
                // 1. Encourage utilization of idle drones.
                // 2. Prioritize urgent missions.
                // 3. Protect tasks with limited alternatives.
                // 4. Minimize travel distance.
                // 5. Account for drone speed.
                // 6. Balance workload.
                // 7. Preserve remaining battery.

                const score =
                    (path.length === 1 ? 24 : 0)
                    + 100 * j.p
                    + 15 / alternatives
                    - dist * (1 + 2 / d.speed)
                    - 1.5 * (path.length - 1)
                    + 4 * (budgets[i] - dist) / d.range;

                choices.push({
                    i,
                    j,
                    score
                });
            }
        }

        choices.sort((a, b) => b.score - a.score);

        let changed = false;

        for (const { i, j } of choices) {
            const path = paths[i];
            const from = path.at(-1);
            const time = path.length - 1;

            // Release this drone's future parking
            // reservation before extending its route.

            for (
                let k = time + 1;
                k <= MAX_HORIZON;
                k++
            ) {
                vertexReserved.delete(
                    vertex(from, k)
                );
            }

            last[from] = time;

            const part = aStar(
                from,
                j,
                time,
                budgets[i]
            );

            // Restore its parking reservation if
            // no safe route exists.

            if (!part) {
                park(from, time);
                continue;
            }

            // Reserve every movement and grid cell.

            for (const n of part.path) {
                const k = path.length;

                edgeReserved.add(
                    edge(path.at(-1), n, k)
                );

                reserve(n, k);

                path.push(n);
            }

            // Protect the final position.

            park(j.n, path.length - 1);

            budgets[i] -= part.cost;

            remaining.delete(j);

            assigned.set(j, i);

            changed = true;

            break;
        }

        // Stop safely if no further task is feasible.

        if (!changed) {
            break;
        }
    }

    // =========================================
    // INDEPENDENT COLLISION AUDIT
    // =========================================

    const end =
        Math.max(...paths.map(p => p.length)) - 1;

    const hits = [];

    const violations = paths
        .flat()
        .filter(n => noFly.has(n))
        .length;

    for (let k = 0; k <= end; k++) {
        for (let i = 0; i < paths.length; i++) {
            for (let j = 0; j < i; j++) {
                const a = at(paths[i], k);
                const b = at(paths[j], k);

                const overlap = a === b;

                const swap =
                    k &&
                    at(paths[i], k - 1) === b &&
                    at(paths[j], k - 1) === a;

                if (overlap || swap) {
                    hits.push({
                        k,
                        a,
                        b,

                        msg:
                            (overlap
                                ? "Overlap"
                                : "Head-on swap") +
                            " · t = " + k +
                            " · " + drones[j].id +
                            " / " + drones[i].id +
                            " · (" + xy(a) + ")" +
                            (
                                overlap
                                    ? ""
                                    : " ↔ (" + xy(b) + ")"
                            )
                    });
                }
            }
        }
    }

    // Reject unsafe smart routes.
    // Both planners must obey NFZ restrictions.

    if (violations || (smart && hits.length)) {
        throw Error("Unsafe route rejected");
    }

    // =========================================
    // PERFORMANCE METRICS
    // =========================================

    const energy = paths.reduce(
        (sum, path) => sum + used(path, end),
        0
    );

    const wrong = [...assigned].filter(
        ([j, i]) => j.sensor !== drones[i].sensor
    ).length;

    const arrivals = new Map();

    for (const [j, i] of assigned) {
        arrivals.set(
            j,
            paths[i].indexOf(j.n)
        );
    }

    const over = paths.filter(
        (path, i) =>
            used(path, end) >
            Math.min(
                drones[i].battery,
                drones[i].range
            )
    ).length;

    if (smart && (over || wrong)) {
        throw Error("Infeasible assignment");
    }

    const done = tasks.filter(j => j.done).length;

    const total = assigned.size + done;

    const points = tasks.reduce(
        (v, j) =>
            v + (
                (j.done || assigned.has(j))
                    ? j.p
                    : 0
            ),
        0
    );

    const score = (
        100 * points /
        tasks.reduce((v, j) => v + j.p, 0)
        - 0.25 * end
        - 0.1 * energy
        - 5 * (hits.length + wrong + over)
    ).toFixed(1);

    return {
        arrivals,
        total,
        over,
        score,
        paths,
        end,
        hits,
        violations,
        assigned,
        energy,
        wrong,
        ms: performance.now() - start
    };
}

// =============================================
// BATTERY CONSUMPTION
// =============================================

function used(p, k) {
    return p
        .slice(1, k + 1)
        .filter((n, i) => n !== p[i])
        .length;
}

const blocked = "Unreachable (Blocked by NFZ)";

// =============================================
// CAPTURE LIVE MISSION STATE
// =============================================

function capture() {
    if (!plans) {
        return true;
    }

    const p = current();

    const positions = p.paths.map(
        path => at(path, t)
    );

    // Prevent replanning from overlapping drones
    // or an invalid baseline battery state.

    if (
        new Set(positions).size !== positions.length ||
        p.paths.some(
            (path, i) =>
                used(path, t) > drones[i].battery
        )
    ) {
        pause();

        log(
            "Invalid baseline state. Rewind or switch to Smart before editing.",
            true
        );

        return false;
    }

    previous = {
        summary: summary(plans[1]),
        owners: new Map(plans[1].assigned)
    };

    // Preserve completed tasks.

    for (const [j, i] of p.assigned) {
        if (
            p.arrivals.get(j) <= t &&
            j.sensor === drones[i].sensor
        ) {
            j.done = drones[i].id;
        }
    }

    // Update current positions and battery levels.

    drones.forEach((d, i) => {
        d.n = positions[i];
        d.battery -= used(p.paths[i], t);
    });

    pause();

    t = 0;

    return true;
}

// =============================================
// BEFORE / AFTER SUMMARY
// =============================================

function summary(p) {
    return (
        p.total + "/" + tasks.length +
        " covered · " +
        p.end + " steps · " +
        p.energy + " cells · " +
        p.score + " pts"
    );
}

// =============================================
// LIVE REPLANNING
// =============================================

function replan() {
    pause();

    t = 0;

    const begin = performance.now();

    // Identify blocked and unreachable tasks.

    for (const j of tasks) {
        j.dist = distances(j.n);

        j.blocked =
            !j.done &&
            drones.every(
                d => !isFinite(j.dist[d.n])
            );

        if (j.blocked) {
            log(j.id + " · " + blocked, true);
        }
    }

    const prep = performance.now() - begin;

    // Run both planners.

    plans = [
        solve(false),
        solve(true)
    ];

    for (const p of plans) {
        p.ms += prep;
    }

    $("log").scrollTop = 0;

    // Report baseline collisions and show
    // corresponding smart drone positions.

    for (const h of plans[0].hits) {
        const ids = h.msg.match(/UAV 0[1-4]/g);

        const moves = ids.map(id => {
            const path = plans[1].paths[
                drones.findIndex(d => d.id === id)
            ];

            return (
                id +
                " (" + xy(at(path, h.k - 1)) + ")" +
                " → (" + xy(at(path, h.k)) + ")"
            );
        });

        log(
            "Baseline · " +
            h.msg +
            "<br>Smart reservations at same step · " +
            moves.join(" / "),
            true
        );
    }

    // Before-and-after performance.

    $("delta").innerHTML =
        (
            previous
                ? "Smart before · " +
                  previous.summary +
                  "<br>"
                : ""
        ) +
        "Smart now · " +
        summary(plans[1]);

    // Log task reassignments.

    if (previous) {
        for (const j of tasks) {
            const a = previous.owners.get(j);
            const b = plans[1].assigned.get(j);

            if (!j.done && a !== b) {
                log(
                    j.id +
                    " · " +
                    (drones[a]?.id || "Open") +
                    " → " +
                    (drones[b]?.id || "Unassigned")
                );
            }
        }
    }

    log(
        "Baseline covered " +
        plans[0].total +
        "/" +
        tasks.length +
        " · " +
        plans[0].hits.length +
        " collisions"
    );

    log(
        "Smart covered " +
        plans[1].total +
        "/" +
        tasks.length +
        " · Space-time reservations verified · 0 collisions"
    );

    // =========================================
    // METRICS COMPARISON TABLE
    // =========================================

    const rows = [
        [
            "Coverage",
            "Assigned tasks divided by all tasks, including blocked tasks",
            p =>
                Math.round(
                    100 * p.total / tasks.length
                ) +
                "%<br>" +
                p.total +
                "/" +
                tasks.length
        ],

        [
            "Objective",
            "100 × priority fraction covered, minus 0.25 per step, 0.1 per move and 5 per collision, sensor error or over-budget drone",
            p => p.score
        ],

        [
            "Over budget",
            "Drones exceeding battery or range",
            p => p.over
        ],

        [
            "Time",
            "Steps until the last drone parks",
            p => p.end + " steps"
        ],

        [
            "Energy",
            "Total cells traveled. Hover costs zero.",
            p => p.energy + " cells"
        ],

        [
            "Collisions",
            "Pairwise overlaps and head-on swaps",
            p => p.hits.length
        ],

        [
            "NFZ violations",
            "Route cells inside restricted airspace",
            p => p.violations
        ],

        [
            "Sensor errors",
            "Tasks assigned to an incompatible sensor",
            p => p.wrong
        ],

        [
            "Runtime",
            "Planning and audit including shared grid analysis",
            p => p.ms.toFixed(2) + " ms"
        ]
    ];

    $("metrics").innerHTML = rows.map(
        ([name, tip, get]) =>
            '<tr title="' + tip + '">' +
            "<td>" + name + "</td>" +
            plans.map(
                p => "<td>" + get(p) + "</td>"
            ).join("") +
            "</tr>"
    ).join("");

    const count = tasks.filter(j => j.blocked).length;

    $("audit").innerHTML =
        "✓ Smart routes verified" +
        "<br>0 conflicts · 0 NFZ violations" +
        (
            count
                ? '<br><span class="warn">' +
                  count +
                  " blocked by NFZ</span>"
                : ""
        );
    // Save Baseline & Smart runs to FastAPI + SQLite backend
    [
        { mode: "baseline", p: plans[0] },
        { mode: "smart", p: plans[1] }
    ].forEach(({ mode, p }) => {
        fetch(`${API_BASE}/api/runs`, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
                mode,
                coverage: `${p.total}/${tasks.length}`,
                completion_time: p.end,
                energy: p.energy,
                conflicts: p.hits.length,
                nfz_violations: p.violations,
                runtime_ms: Number(p.ms.toFixed(2))
            })
        }).catch(() => {
            // Backend offline — keep frontend running smoothly
        });
    });

    select(active);
}

// =============================================
// SELECT ACTIVE PLANNER
// =============================================

function select(i) {
    pause();

    active = i;
    t = 0;

    $("base").classList.toggle("active", !i);
    $("smart").classList.toggle("active", !!i);

    $("seek").max = current().end;

    $("count").textContent =
        current().total +
        "/" +
        tasks.length +
        " covered";

    $("queue").innerHTML = [...tasks]
        .sort(
            (a, b) =>
                b.blocked - a.blocked ||
                a.id.localeCompare(b.id)
        )
        .map(j => {
            const d = drones[
                current().assigned.get(j)
            ];

            const priorityControl = j.done
                ? "Complete"
                : '<select aria-label="Priority for ' +
                  j.id +
                  '" title="Change priority while keeping the required sensor">' +
                  [3, 2, 1].map(p =>
                      "<option " +
                      (p === j.p ? "selected" : "") +
                      ' value="' +
                      p +
                      '">P' +
                      p +
                      "</option>"
                  ).join("") +
                  "</select>";

            const information =
                j.done ||
                (
                    j.blocked
                        ? '<span class="warn">' +
                          blocked +
                          "</span>"

                        : d
                            ? d.id +
                              " · t = " +
                              current().arrivals.get(j) +
                              (
                                  d.sensor !== j.sensor
                                      ? " · Sensor mismatch"
                                      : ""
                              )

                            : explain(j)
                );

            return (
                '<div data-task="' +
                j.id +
                '" title="Highlight cell (' +
                xy(j.n) +
                ')">' +

                "<b>" +
                j.id +
                "</b> &nbsp; " +

                priorityControl +

                " · " +
                j.sensor +
                "<br>" +

                information +

                "</div>"
            );
        })
        .join("");

    // Task highlighting and priority editing.

    for (const row of $("queue").children) {
        const j = tasks.find(
            job => job.id === row.dataset.task
        );

        row.onclick = () => {
            focusCell = j.n;
        };

        const input = row.querySelector("select");

        if (input) {
            input.onchange = () => {
                const value = +input.value;

                if (!capture()) {
                    input.value = j.p;
                    return;
                }

                j.p = value;

                replan();
            };
        }
    }

    update();
}

// =============================================
// EXPLAIN UNASSIGNED TASKS
// =============================================

function explain(j) {
    const options = drones.filter(
        d =>
            d.sensor === j.sensor &&
            isFinite(j.dist[d.n])
    );

    if (!options.length) {
        return "No matching sensor can reach this area";
    }

    if (
        options.some(
            d =>
                j.dist[d.n] <=
                Math.min(d.range, d.battery)
        )
    ) {
        return "Unassigned · route or fleet capacity limit";
    }

    return (
        "Insufficient charge · " +

        options.map(
            d =>
                d.id.slice(-2) +
                " needs " +
                j.dist[d.n] +
                ", has " +
                d.battery
        ).join(" / ")
    );
}

// =============================================
// DRONE STATUS
// =============================================

function status(i) {
    const d = drones[i];
    const p = current();
    const path = p.paths[i];

    if (path.length > 1) {
        return t === path.length - 1
            ? "Parked"
            : "Route · " +
              [...p.assigned]
                  .filter(([j, k]) => k === i)
                  .map(([j]) => j.id)
                  .join(" → ");
    }

    const open = tasks.filter(
        j =>
            !j.done &&
            !j.blocked &&
            j.sensor === d.sensor
    );

    const min = Math.min(
        ...open.map(j => j.dist[d.n])
    );

    return (
        "Idle · " +
        (
            !isFinite(min)
                ? "No reachable matching task"

                : min > d.battery
                    ? "Nearest " +
                      d.sensor +
                      " task needs " +
                      min +
                      " cells, has " +
                      d.battery

                    : "No remaining feasible assignment"
        )
    );
}

// =============================================
// UPDATE DRONE CARDS AND TIME
// =============================================

function update() {
    $("seek").value = t;

    $("step").textContent =
        "t = " +
        t +
        " / " +
        current().end;

    $("fleet").innerHTML = drones.map(
        (d, i) => {
            const path = current().paths[i];

            const left =
                d.battery - used(path, t);

            const color =
                left < 10
                    ? "#ff826f"
                    : d.color;

            return `
                <article
                    title="Battery in cells remaining at this step. Speed in cells per minute affects assignment. Each move takes one grid step."
                    style="--color:${color}"
                >
                    <i>${d.sensor}</i>

                    <b style="color:${d.color}">
                        ✥ &nbsp; ${d.id}
                    </b>

                    <p>
                        ${d.speed} cells/min
                        &nbsp; · &nbsp;
                        Range ${d.range}
                    </p>

                    <i style="color:${color}">
                        ${left} / ${d.range}
                    </i>

                    Battery

                    <meter
                        min="0"
                        max="${d.range}"
                        value="${Math.max(0, left)}"
                    ></meter>

                    <div class="reason">
                        ${status(i)}
                    </div>
                </article>
            `;
        }
    ).join("");
}

// =============================================
// PLAYBACK CONTROLS
// =============================================

function pause() {
    clearInterval(timer);

    timer = null;

    $("play").textContent = "▶ Play";
}

$("play").onclick = () => {
    if (timer) {
        return pause();
    }

    if (!current().end) {
        return;
    }

    if (t === current().end) {
        t = 0;
    }

    update();

    $("play").textContent = "Ⅱ Pause";

    timer = setInterval(() => {
        t++;

        update();

        if (t >= current().end) {
            pause();
        }
    }, 500);
};

$("seek").oninput = e => {
    pause();

    t = +e.target.value;

    update();
};

$("replay").onclick = () => {
    pause();

    t = 0;

    $("play").click();
};

// =============================================
// PLANNER BUTTONS
// =============================================

$("base").onclick = () => select(0);

$("smart").onclick = () => select(1);

$("preset").onchange = reset;

let planFeedbackTimer;

$("plan").onclick = () => {
    const btn = $("plan");

    if (!capture()) {
        $("audit").innerHTML =
            '<span class="warn">Invalid baseline state. Rewind or switch to Smart before replanning.</span>';
        return;
    }

    replan();
    log("Live mission replanned · " + summary(plans[1]));

    clearTimeout(planFeedbackTimer);
    btn.textContent = "✓ Re-planned";
    planFeedbackTimer = setTimeout(() => {
        btn.innerHTML = "&#8635; &nbsp; Re-plan Live Mission";
    }, 1500);
};

$("restart").onclick = reset;

// =============================================
// REPLACE BATTERIES
// =============================================

$("charge").onclick = () => {
    if (capture()) {
        drones.forEach(d => {
            d.battery = d.range;
        });

        replan();

        log("Batteries replaced at current positions");
    }
};

// =============================================
// RANDOM BATTERY DRAIN
// =============================================

$("drain").onclick = () => {
    if (!capture()) {
        return;
    }

    const pool = drones.filter(
        d => d.battery
    );

    const d = pool[
        Math.floor(Math.random() * pool.length)
    ];

    if (!d) {
        replan();

        return log(
            "All batteries empty",
            true
        );
    }

    d.battery = Math.floor(d.battery / 4);

    replan();

    log(
        d.id +
        " battery dropped to " +
        d.battery +
        " cells",
        true
    );
};

// =============================================
// GRID EDITING MODES
// =============================================

const modes = [
    "block",
    "urgent",
    "normal"
];

modes.forEach((id, i) => {
    $(id).onclick = () => {
        mode = i;

        modes.forEach((key, k) => {
            $(key).classList.toggle(
                "active",
                i === k
            );
        });
    };
});

$("block").click();

// =============================================
// INTERACTIVE GRID
// =============================================

$("grid").onclick = e => {
    const r = e.target.getBoundingClientRect();

    const n =
        Math.min(
            19,
            Math.floor(20 * e.offsetX / r.width)
        ) +

        20 * Math.min(
            19,
            Math.floor(20 * e.offsetY / r.height)
        );

    // Protect occupied cells.

    if (
        current().paths.some(
            path => at(path, t) === n
        )
    ) {
        return log(
            "Occupied cell protected",
            true
        );
    }

    // Prevent duplicate tasks.

    if (
        mode &&
        tasks.some(j => j.n === n)
    ) {
        return log(
            "Task already present",
            true
        );
    }

    if (!capture()) {
        return;
    }

    // Toggle NFZ.

    if (!mode) {
        if (!noFly.delete(n)) {
            noFly.add(n);
        }
    }

    // Add new inspection task.

    else if (tasks.some(j => j.n === n)) {
        return log(
            "Task already present",
            true
        );
    }

    else {
        add(n, mode === 1 ? 3 : 2);
    }

    replan();
};

// =============================================
// LEGEND
// =============================================

$("legend").innerHTML = [
    [
        "✥ Drone",
        "Colored aircraft and matching dashed route",
        "#56eaca"
    ],

    [
        "◆ P3 Urgent",
        "High priority thermal",
        priority[3]
    ],

    [
        "◆ P2 Medium",
        "Medium priority camera",
        priority[2]
    ],

    [
        "◆ P1 Low",
        "Low priority camera",
        priority[1]
    ],

    [
        "▧ NFZ",
        "Restricted airspace",
        "#ff817e"
    ]
].map(
    ([label, title, color]) =>
        '<span title="' +
        title +
        '" style="color:' +
        color +
        '">' +
        label +
        "</span>"
).join("");

// =============================================
// CANVAS DRAWING UTILITIES
// =============================================

const point = n => [
    X(n) * 50 + 25,
    Y(n) * 50 + 25
];

function line(x, y, a, b, color, width = 2) {
    ctx.strokeStyle = color;

    ctx.lineWidth = width;

    ctx.beginPath();

    ctx.moveTo(x, y);

    ctx.lineTo(a, b);

    ctx.stroke();
}

function circle(x, y, r, color, width = 2) {
    ctx.beginPath();

    ctx.arc(
        x,
        y,
        r,
        0,
        Math.PI * 2
    );

    ctx.lineWidth = width;

    ctx.strokeStyle = color;

    ctx.stroke();
}

// =============================================
// MAIN CANVAS RENDERING
// =============================================

function draw(now) {
    // Background

    ctx.fillStyle = "#071622";

    ctx.fillRect(
        0,
        0,
        1000,
        1000
    );

    // 20 × 20 grid

    for (let i = 0; i <= 1000; i += 50) {
        line(
            i, 0,
            i, 1000,
            "#193041"
        );

        line(
            0, i,
            1000, i,
            "#193041"
        );
    }

    // Radar circles

    for (let r = 100; r <= 500; r += 100) {
        circle(
            500,
            500,
            r,
            "#18405277"
        );
    }

    // =========================================
    // HATCHED NO-FLY ZONES
    // =========================================

    for (const n of noFly) {
        const [x, y] = point(n);

        ctx.fillStyle = "#512937";

        ctx.fillRect(
            x - 24,
            y - 24,
            48,
            48
        );

        for (let i = -40; i <= 40; i += 12) {
            line(
                x + Math.max(-24, i - 24),
                y + Math.min(24, i + 24),
                x + Math.min(24, i + 24),
                y + Math.max(-24, i - 24),
                "#ae515a",
                3
            );
        }
    }

    const p = current();

    // =========================================
    // GLOWING DASHED FLIGHT PATHS
    // =========================================

    p.paths.forEach((path, i) => {
        ctx.save();

        ctx.strokeStyle = colors[i];

        ctx.shadowColor = colors[i];

        ctx.shadowBlur = 10;

        ctx.globalAlpha = 0.8;

        ctx.lineWidth = 4;

        ctx.setLineDash([13, 10]);

        ctx.beginPath();

        path.forEach(n => {
            ctx.lineTo(...point(n));
        });

        ctx.stroke();

        ctx.restore();
    });

    // =========================================
    // TASK MARKERS
    // =========================================

    for (const j of tasks) {
        const [x, y] = point(j.n);

        const c = j.done
            ? "#557081"
            : priority[j.p];

        // Highlight selected task.

        if (j.n === focusCell) {
            circle(
                x,
                y,
                31,
                "white",
                3
            );
        }

        // Pulse high-priority tasks.

        if (!j.done && j.p === 3) {
            circle(
                x,
                y,
                20 + 5 * Math.sin(now / 300),
                c + "aa",
                3
            );
        }

        ctx.save();

        ctx.translate(x, y);

        ctx.rotate(Math.PI / 4);

        ctx.fillStyle = c;

        ctx.fillRect(
            -10,
            -10,
            20,
            20
        );

        ctx.fillStyle = "#071622";

        ctx.fillRect(
            -4,
            -4,
            8,
            8
        );

        ctx.restore();
    }

    // =========================================
    // DRONE RENDERING
    // =========================================

    p.paths.forEach((path, i) => {
        const [x, y] = point(
            at(path, t)
        );

        const c = colors[i];

        ctx.fillStyle = "#06121f";

        ctx.fillRect(
            x - 21,
            y - 21,
            42,
            42
        );

        // Propellers and arms

        for (const a of [-13, 13]) {
            for (const b of [-13, 13]) {
                line(
                    x,
                    y,
                    x + a,
                    y + b,
                    c,
                    5
                );

                circle(
                    x + a,
                    y + b,
                    7,
                    c,
                    4
                );
            }
        }

        // Drone body

        ctx.fillStyle = c;

        ctx.fillRect(
            x - 7,
            y - 8,
            14,
            16
        );

        // Drone identifier

        ctx.font = "bold 21px monospace";

        ctx.fillText(
            "0" + (i + 1),
            x > 950 ? x - 49 : x + 23,
            y - 7
        );
    });

    // =========================================
    // COLLISION WARNING RINGS
    // =========================================

    for (const h of p.hits) {
        if (h.k === t) {
            for (const n of [h.a, h.b]) {
                circle(
                    ...point(n),
                    32,
                    "#ff243d",
                    7
                );
            }
        }
    }

    requestAnimationFrame(draw);
}

// =============================================
// START APPLICATION
// =============================================

reset();

requestAnimationFrame(draw);
