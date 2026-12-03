"""Deterministic, single-object OVN query parsing and query-scoped base vocabulary."""
from dataclasses import dataclass
import json
from pathlib import Path
import re
import yaml

from .verification import CLASSES, QUERY_CATEGORIES, WORDS

COLORS = ('black', 'white', 'gray', 'brown', 'blue', 'green', 'yellow',
          'beige', 'red', 'orange', 'purple')
MATERIALS = ('wooden', 'metal', 'plastic', 'leather', 'fabric', 'glass')
STYLES = ('office', 'dining', 'folding', 'modern', 'traditional')
DIMENSIONS = {'color': COLORS, 'material': MATERIALS, 'style': STYLES}
MODIFIER_ALIASES = {'grey': 'gray', 'wood': 'wooden', 'metallic': 'metal',
                    'cloth': 'fabric'}
SUPPORTED_MODIFIERS = set().union(*DIMENSIONS.values()) | set(MODIFIER_ALIASES)
LEGACY_ALIASES = {'chair': 'chair', 'table': 'table', 'coffee table': 'table',
                  'dining table': 'table', 'desk': 'table', 'sofa': 'sofa',
                  'couch': 'sofa', 'lounge': 'sofa', 'bed': 'bed', 'hospital bed': 'bed'}
RELATION = re.compile(
    r'\b(?:next to|near|beside|behind|under|above|between|and|or|on|in|at|by|with|'
    r'over|below|inside|outside|around|onto|into|against|from|of)\b'
)
NOUN = re.compile(r'^[a-z][a-z-]*(?: [a-z][a-z-]*){0,4}$')


def normalize(value):
    if not isinstance(value, str):
        raise ValueError('expected text')
    return ' '.join(value.lower().strip().split())


def normalize_modifier(value):
    value = normalize(value)
    return MODIFIER_ALIASES.get(value, value)


def load_aliases(path=None):
    aliases = dict(LEGACY_ALIASES)
    if path:
        for category, variants in yaml.safe_load(Path(path).read_text())['categories'].items():
            category = normalize(category)
            for alias in [category, *variants]:
                key = normalize(alias)
                if key in aliases and aliases[key] != category:
                    raise ValueError(f'conflicting category alias {key}')
                aliases[key] = category
    return aliases


@dataclass(frozen=True)
class Query:
    category: str
    colors: tuple = ()
    attributes: tuple = ()
    raw_query: str = ''

    def as_dict(self):
        return dict(category=self.category, colors=list(self.colors),
                    attributes=list(self.attributes), raw_query=self.raw_query)

    @property
    def dimensions(self):
        return dimensions(self.as_dict())


def dimensions(query):
    result = {}
    for value in [*query.get('colors', []), *query.get('attributes', [])]:
        value = normalize_modifier(value)
        dim = next((name for name, words in DIMENSIONS.items() if value in words), None)
        if dim is None:
            raise ValueError(f'unsupported visual modifier: {value}')
        if dim in result and result[dim] != value:
            raise ValueError(f'only one dominant {dim} per query')
        result[dim] = value
    return result


def parse_query(text, aliases=None):
    aliases = LEGACY_ALIASES if aliases is None else aliases
    raw = text
    text = normalize(text)
    if not text:
        raise ValueError('empty query')
    if text.startswith('{'):
        # JSON parsing must preserve the values of the original text, not lowercase keys first.
        data = json.loads(raw)
        if not isinstance(data, dict) or set(data) - {'category', 'color', 'colors', 'attributes'}:
            raise ValueError('expected category/color/attributes JSON')
        category = normalize(data.get('category'))
        colors = data.get('colors', [])
        attrs = data.get('attributes', [])
        if not isinstance(colors, list) or not isinstance(attrs, list):
            raise ValueError('colors/attributes must be arrays')
        if 'color' in data:
            colors.append(data['color'])
        colors = [normalize_modifier(value) for value in colors]
        if any(value not in COLORS for value in colors):
            raise ValueError('color/colors must contain supported colors')
        mods = [*colors, *attrs]
    else:
        # Longest known category suffix preserves e.g. coffee table and dining table.
        known = [a for a in aliases if text == a or text.endswith(' ' + a)]
        category = max(known, key=len) if known else None
        if category:
            prefix = text[:-len(category)].strip()
            mods = prefix.split() if prefix else []
        else:
            words = text.split()
            mods = []
            while words and words[0] in SUPPORTED_MODIFIERS:
                mods.append(words.pop(0))
            category = ' '.join(words)
    if not NOUN.fullmatch(category) or (category not in aliases and RELATION.search(category)):
        raise ValueError('expected single physical object category (no spatial relation)')
    category = aliases.get(category, category)
    if category in ('floor', 'wall', 'ceiling', 'ground', 'room'):
        raise ValueError('not a queryable physical object')
    if SUPPORTED_MODIFIERS.intersection(category.split()):
        raise ValueError('category contains a visual modifier')
    ds = dimensions({'attributes': mods})
    return Query(category, (ds['color'],) if 'color' in ds else (),
                 tuple(ds[k] for k in ('material', 'style') if k in ds), raw)


def query_vocabulary(category, aliases, verifier_words):
    """Leave the original model vocabulary *identical* for legacy queries."""
    base = list(WORDS)
    expanded = list(verifier_words)
    mapping = dict(CLASSES)
    if category not in QUERY_CATEGORIES:
        if category not in base:
            base.append(category)
        if category not in expanded:
            expanded.append(category)
        synonyms = {category} | {word for word, group in aliases.items() if group == category}
        for label in set(base + expanded):
            if any(token.strip().lower() in synonyms for token in label.split(',')):
                mapping[label] = category
    return base, expanded, mapping
