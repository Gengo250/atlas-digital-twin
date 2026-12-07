"""Camera catalogue settings, performance profiles and inference scheduling (Phase 15).

Registration is not activation. Every camera of the catalogue (the scene's eight fixed industrial cameras, the
fleet's onboard cameras, configured physical sources) is registered and viewable; what runs on each of them is a
separate, per-source setting:

    inference_enabled     the model runs continuously on this source (operator setting, persisted by the Gateway)
    inference_fps         target inference rate (the scheduler may grant less, never more)
    occupancy             the source's observations feed the Gateway's operational occupancy (needs inference)
    preview_quality       default quality of the raw/processed video sent to viewers (auto | low | medium | high)
    preview_fps           raw-video rate while someone watches and inference does not run
    image_size            detector input size for this source (None: the source's / model's default)
    confidence_threshold  operating point of this source (None: the service's global threshold)

Effective settings = profile defaults (by source kind and id) <- persisted Gateway settings <- runtime overrides.
A viewer can also ask for inference while it watches (``demand``, the 3D twin's "Detecção de objetos" toggle and
the operations console's overlay): that is not a configuration change and ends with the last such viewer.

Scheduling: one shared model, a total inference budget per profile (frames per second over all sources). Sources
that want inference are served by tier, then by max-min fairness inside a tier (water filling):

    tier 0  operational   inference + occupancy (the cameras the navigation safety relies on)
    tier 1  viewed        a viewer asked for inference, or an enabled source someone is watching
    tier 2  background    inference enabled, no occupancy contribution, nobody watching

A source whose fair share falls below ``min_fps`` is PAUSED (no inference, raw video still available), never
silently slowed to a rate the tracker cannot follow. Navigation never waits on any of this: the budget exists so
that the perception service leaves CPU/GPU to the engine, Nav2 and the Gateway.
"""
from dataclasses import dataclass, field, asdict
import math

QUALITIES = ('auto', 'low', 'medium', 'high')
# Longest image side sent to a viewer per quality (the processed frame keeps its own resolution for inference).
QUALITY_WIDTH = {'low': 640, 'medium': 960, 'high': 1920}
# Raw-video capture size per quality (16:9 fixed cameras; onboard cameras keep their 4:3 capture size, scaled).
PREVIEW_SIZE = {'low': (640, 360), 'medium': (960, 540), 'high': (1280, 720)}
IMAGE_SIZES = (480, 640, 800, 960, 1280)
TIERS = {0: 'operational', 1: 'viewed', 2: 'background'}


class SettingsError(ValueError):
    pass


@dataclass
class SourceSettings:
    inference_enabled: bool = False
    inference_fps: float = 3.0
    occupancy: bool = False
    preview_quality: str = 'auto'
    preview_fps: float = 4.0
    image_size: int | None = None
    confidence_threshold: float | None = None

    FIELDS = ('inference_enabled', 'inference_fps', 'occupancy', 'preview_quality', 'preview_fps', 'image_size', 'confidence_threshold')

    def merged(self, changes):
        """A copy with ``changes`` applied (validated; unknown keys refused)."""
        out = SourceSettings(**asdict(self))
        for k, v in validate(changes).items():
            setattr(out, k, v)
        return out

    def public(self):
        return asdict(self)


def validate(changes):
    """Validated copy of a settings patch. Same rules as the Gateway (digital_twin_gateway.ops.configstore)."""
    if not isinstance(changes, dict):
        raise SettingsError('settings must be an object')
    unknown = set(changes)-set(SourceSettings.FIELDS)
    if unknown:
        raise SettingsError(f'unknown settings: {", ".join(sorted(unknown))}')
    out = {}
    for k, v in changes.items():
        if k in ('inference_enabled', 'occupancy'):
            if not isinstance(v, bool):
                raise SettingsError(f'{k} must be true or false')
        elif k in ('inference_fps', 'preview_fps'):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not (.2 <= v <= 15):
                raise SettingsError(f'{k} must be between 0.2 and 15')
            v = float(v)
        elif k == 'preview_quality':
            if v not in QUALITIES:
                raise SettingsError(f'preview_quality must be one of {", ".join(QUALITIES)}')
        elif k == 'image_size':
            if v is not None and v not in IMAGE_SIZES:
                raise SettingsError(f'image_size must be one of {", ".join(map(str, IMAGE_SIZES))} or null')
        elif k == 'confidence_threshold':
            if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or not (.05 <= v <= .95)):
                raise SettingsError('confidence_threshold must be between 0.05 and 0.95 or null')
            v = None if v is None else float(v)
        out[k] = v
    return out


@dataclass
class Profile:
    """A performance profile: total inference budget and default settings by source kind / id."""
    name: str
    description: str = ''
    max_inference_fps: float | None = None          # total over all sources (None: unlimited)
    min_fps: float = .5                              # below this a source is paused rather than starved
    defaults: dict = field(default_factory=dict)     # kind ('sim_fixed', 'sim_onboard', 'physical') -> settings
    sources: dict = field(default_factory=dict)      # source id -> settings (on top of the kind defaults)

    def settings_for(self, source_id, kind):
        group = 'physical' if kind not in ('sim_fixed', 'sim_onboard') else kind
        base = SourceSettings()
        base = base.merged(self.defaults.get(group, {}))
        return base.merged(self.sources.get(source_id, {}))


def load_profiles(raw):
    """``profiles`` section of configs/inference.yaml → {name: Profile} (validated)."""
    out = {}
    for name, p in (raw or {}).items():
        p = dict(p or {})
        prof = Profile(name=name, description=str(p.get('description', '')), max_inference_fps=p.get('max_inference_fps'),
                       min_fps=float(p.get('min_fps', .5)), defaults=p.get('defaults', {}) or {}, sources=p.get('sources', {}) or {})
        for group in prof.defaults.values():
            validate(group)
        for s in prof.sources.values():
            validate(s)
        out[name] = prof
    return out


@dataclass
class Demand:
    source_id: str
    target_fps: float
    tier: int


def allocate(demands, budget=None, min_fps=.5):
    """Inference rate per source: tiers in order, max-min fair inside a tier, nothing below ``min_fps``.

    ``budget`` None = unlimited (every source gets its target). Returns {source_id: fps} for every demand (0 =
    paused by the budget)."""
    out = {d.source_id: 0. for d in demands}
    remaining = math.inf if budget is None else max(0., float(budget))
    for tier in sorted({d.tier for d in demands}):
        group = sorted((d for d in demands if d.tier == tier), key=lambda d: (d.target_fps, d.source_id))
        # Water filling: the smallest targets are satisfied first; the rest share what is left equally.
        left = list(group)
        while left:
            share = remaining/len(left)
            d = left[0]
            if d.target_fps <= share:
                out[d.source_id] = d.target_fps
                remaining -= d.target_fps
                left.pop(0)
                continue
            if share >= min_fps:
                for d in left:
                    out[d.source_id] = share
                remaining -= share*len(left)
                left = []
                continue
            # Not enough for everybody at min_fps: serve as many as possible at min_fps (stable order by id), pause the rest.
            for d in sorted(left, key=lambda d: d.source_id):
                if remaining >= min_fps:
                    out[d.source_id] = min_fps
                    remaining -= min_fps
            left = []
    return {k: round(v, 3) for k, v in out.items()}


def tier_of(settings: SourceSettings, viewers_with_inference: int, viewers: int):
    """Scheduling tier of a source that wants inference, or None when it does not."""
    if settings.inference_enabled and settings.occupancy:
        return 0
    if viewers_with_inference or (settings.inference_enabled and viewers):
        return 1
    if settings.inference_enabled:
        return 2
    return None


def preview_size(kind, quality, capture_size):
    """Capture size for raw video at ``quality``: never larger than the source's own capture size."""
    cw, ch = capture_size
    if quality in ('auto', None):
        quality = 'medium'
    width = min(cw, PREVIEW_SIZE[quality][0])
    return width, int(round(ch*width/cw/2))*2
