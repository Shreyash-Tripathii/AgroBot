"""SQLite crop registry with spatial de-duplication (ROS-free).

One row per physical vegetable. A new observation within `radius` (3D Euclidean, map frame) of an existing
record is merged into it: running average of the position, obs_count + 1, last_seen updated, and the label
(type / maturity / confidence / snapshot) replaced only when the new confidence is higher. A record is
confirmed once obs_count >= confirm_count.
"""
from __future__ import annotations

import math
import functools
import sqlite3
import threading
import time
from dataclasses import dataclass

SCHEMA = """
CREATE TABLE IF NOT EXISTS vegetables (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    veg_type    TEXT    NOT NULL,
    maturity    TEXT    NOT NULL,
    confidence  REAL    NOT NULL,
    map_x       REAL    NOT NULL,
    map_y       REAL    NOT NULL,
    map_z       REAL    NOT NULL,
    obs_count   INTEGER NOT NULL DEFAULT 1,
    confirmed   INTEGER NOT NULL DEFAULT 0,
    image_path  TEXT,
    last_seen   REAL    NOT NULL,
    needs_review INTEGER NOT NULL DEFAULT 0
);
CREATE INDEX IF NOT EXISTS idx_xy ON vegetables (map_x, map_y);
CREATE TABLE IF NOT EXISTS meta (key TEXT PRIMARY KEY, value TEXT);
"""
COLUMNS = ("id", "veg_type", "maturity", "confidence", "map_x", "map_y", "map_z", "obs_count", "confirmed",
           "image_path", "last_seen", "needs_review")


@dataclass
class Record:
    id: int
    veg_type: str
    maturity: str
    confidence: float
    map_x: float
    map_y: float
    map_z: float
    obs_count: int
    confirmed: int
    image_path: str | None
    last_seen: float
    needs_review: int = 0


def _locked(fn):
    """One thread at a time: the node's callbacks share one sqlite connection (check_same_thread=False)."""
    @functools.wraps(fn)
    def wrapper(self, *a, **k):
        with self._lock:
            return fn(self, *a, **k)
    return wrapper


class CropRegistry:
    def __init__(self, path: str, radius: float = 0.12, confirm_count: int = 3):
        self.radius = radius
        self.confirm_count = confirm_count
        self._lock = threading.RLock()
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.db.executescript(SCHEMA)
        if "needs_review" not in [r[1] for r in self.db.execute("PRAGMA table_info(vegetables)")]:
            self.db.execute("ALTER TABLE vegetables ADD COLUMN needs_review INTEGER NOT NULL DEFAULT 0")   # old db
        self.db.commit()
        self.raw_observations = int(self._meta("raw_observations", "0"))

    def _meta(self, key: str, default: str) -> str:
        row = self.db.execute("SELECT value FROM meta WHERE key = ?", (key,)).fetchone()
        return row[0] if row else default

    @_locked
    def nearest(self, x: float, y: float, z: float) -> tuple[Record, float] | None:
        """Closest record within the merge radius (bounding-box prefilter, then exact distance)."""
        r = self.radius
        rows = self.db.execute(
            f"SELECT {', '.join(COLUMNS)} FROM vegetables WHERE map_x BETWEEN ? AND ? AND map_y BETWEEN ? AND ? "
            "AND map_z BETWEEN ? AND ?", (x - r, x + r, y - r, y + r, z - r, z + r)).fetchall()
        best = None
        for row in rows:
            rec = Record(*row)
            d = math.dist((x, y, z), (rec.map_x, rec.map_y, rec.map_z))
            if d <= r and (best is None or d < best[1]):
                best = (rec, d)
        return best

    @_locked
    def observe(self, veg_type: str, maturity: str, confidence: float, x: float, y: float, z: float,
                stamp: float | None = None) -> tuple[Record, bool, bool]:
        """Merge one observation. Returns (record, is_new, label_improved): label_improved = save a snapshot."""
        stamp = time.time() if stamp is None else stamp
        self.raw_observations += 1
        self.db.execute("INSERT OR REPLACE INTO meta (key, value) VALUES ('raw_observations', ?)",
                        (str(self.raw_observations),))
        hit = self.nearest(x, y, z)
        if hit is None:
            cur = self.db.execute(
                "INSERT INTO vegetables (veg_type, maturity, confidence, map_x, map_y, map_z, obs_count, confirmed, "
                "last_seen) VALUES (?, ?, ?, ?, ?, ?, 1, ?, ?)",
                (veg_type, maturity, confidence, x, y, z, int(self.confirm_count <= 1), stamp))
            self.db.commit()
            return self.get(cur.lastrowid), True, True
        rec, _ = hit
        n = rec.obs_count + 1
        nx, ny, nz = ((rec.map_x * rec.obs_count + x) / n, (rec.map_y * rec.obs_count + y) / n,
                      (rec.map_z * rec.obs_count + z) / n)
        better = confidence > rec.confidence
        self.db.execute(
            "UPDATE vegetables SET map_x = ?, map_y = ?, map_z = ?, obs_count = ?, confirmed = ?, last_seen = ? "
            "WHERE id = ?", (nx, ny, nz, n, int(n >= self.confirm_count), stamp, rec.id))
        if better:
            self.db.execute("UPDATE vegetables SET veg_type = ?, maturity = ?, confidence = ? WHERE id = ?",
                            (veg_type, maturity, confidence, rec.id))
        self.db.commit()
        return self.get(rec.id), False, better

    @_locked
    def absorb_satellites(self, now: float, settle_s: float = 5.0, factor: float = 1.5,
                          ratio: float = 0.2) -> list[tuple[int, int]]:
        """Fold weak clusters into a strong neighbour: a record with < ratio x the observations of another record
        within factor x radius is the same fruit seen partially (e.g. a sliver beside a leaf, whose box centre is
        biased). Its observations are added to the neighbour (weighted position average). Only clusters not seen for
        settle_s are judged, so a real neighbouring fruit first gets the chance to build up its own count.
        Returns [(absorbed id, into id)]."""
        merged = []
        recs = sorted(self.all(), key=lambda r: -r.obs_count)
        gone: set[int] = set()
        for big in recs:
            if big.id in gone:
                continue
            for small in recs:
                if (small.id == big.id or small.id in gone or small.obs_count >= ratio * big.obs_count or
                        now - small.last_seen < settle_s):
                    continue
                if math.dist((big.map_x, big.map_y, big.map_z),
                             (small.map_x, small.map_y, small.map_z)) > factor * self.radius:
                    continue
                n = big.obs_count + small.obs_count
                pos = [(getattr(big, k) * big.obs_count + getattr(small, k) * small.obs_count) / n
                       for k in ("map_x", "map_y", "map_z")]
                self.db.execute("UPDATE vegetables SET map_x = ?, map_y = ?, map_z = ?, obs_count = ?, confirmed = ?, "
                                "last_seen = ? WHERE id = ?", (*pos, n, int(n >= self.confirm_count),
                                                                max(big.last_seen, small.last_seen), big.id))
                if small.confidence > big.confidence:
                    self.db.execute("UPDATE vegetables SET veg_type = ?, maturity = ?, confidence = ?, image_path = COALESCE(?, image_path) "
                                    "WHERE id = ?", (small.veg_type, small.maturity, small.confidence,
                                                     small.image_path, big.id))
                self.db.execute("DELETE FROM vegetables WHERE id = ?", (small.id,))
                gone.add(small.id)
                merged.append((small.id, big.id))
                big = self.get(big.id)
        if merged:
            self.db.commit()
        return merged

    @_locked
    def flag_for_review(self, x: float, y: float, z: float, stamp: float, radius_factor: float = 1.5) -> Record:
        """The scanner could not verify the vegetable at (x, y, z) (occluded): flag the nearest record within
        radius_factor x radius, or add an unconfirmed placeholder so it is not forgotten."""
        r = self.radius * radius_factor
        best = None
        for rec in self.all():
            d = math.dist((x, y, z), (rec.map_x, rec.map_y, rec.map_z))
            if d <= r and (best is None or d < best[1]):
                best = (rec, d)
        if best is not None:
            self.db.execute("UPDATE vegetables SET needs_review = 1 WHERE id = ?", (best[0].id,))
            self.db.commit()
            return self.get(best[0].id)
        cur = self.db.execute(
            "INSERT INTO vegetables (veg_type, maturity, confidence, map_x, map_y, map_z, obs_count, confirmed, "
            "last_seen, needs_review) VALUES ('unknown', 'unknown', 0.0, ?, ?, ?, 0, 0, ?, 1)", (x, y, z, stamp))
        self.db.commit()
        return self.get(cur.lastrowid)

    @_locked
    def set_reviewed(self, rec_id: int, needs_review: bool) -> None:
        self.db.execute("UPDATE vegetables SET needs_review = ? WHERE id = ?", (int(needs_review), rec_id))
        self.db.commit()

    @_locked
    def set_image(self, rec_id: int, path: str) -> None:
        self.db.execute("UPDATE vegetables SET image_path = ? WHERE id = ?", (path, rec_id))
        self.db.commit()

    @_locked
    def get(self, rec_id: int) -> Record:
        return Record(*self.db.execute(f"SELECT {', '.join(COLUMNS)} FROM vegetables WHERE id = ?",
                                       (rec_id,)).fetchone())

    @_locked
    def all(self, confirmed_only: bool = False) -> list[Record]:
        q = f"SELECT {', '.join(COLUMNS)} FROM vegetables" + (" WHERE confirmed = 1" if confirmed_only else "")
        return [Record(*row) for row in self.db.execute(q + " ORDER BY id").fetchall()]

    @_locked
    def close(self) -> None:
        self.db.close()
