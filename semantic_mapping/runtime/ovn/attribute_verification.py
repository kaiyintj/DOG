"""Stage 1c frozen SigLIP + tight M-Auto; no model loading on pure category queries."""
from pathlib import Path
import os

import cv2
import numpy as np
import yaml

from .query_parser import DIMENSIONS, dimensions
from .verification import FRAME_COUNT, viewpoint_score, viewpoint_verdict

ATTRIBUTE_THETA = .005
MIN_POINTS = 20
MIN_MASK_RATIO = .003
MIN_SPAN_RATIO = .02
MIN_EXTENT = 8


def raw_crop(image, anchor):
    if anchor is None:
        return None, None
    x0, y0, x1, y1 = map(float, anchor)
    box = (max(0, round(x0)), max(0, round(y0)),
           min(image.shape[1], round(x1)), min(image.shape[0], round(y1)))
    x0, y0, x1, y1 = box
    return ((image[y0:y1, x0:x1], box) if min(x1-x0, y1-y0) >= 8 else (None, None))


def tight_crop(image, mask, box):
    x0, y0, x1, y1 = box
    rgb = image[y0:y1, x0:x1]
    m = mask[y0:y1, x0:x1].astype(np.uint8)
    rad = max(1, int(round(.015 * min(rgb.shape[:2]))))
    dil = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*rad+1, 2*rad+1)))
    y, x = np.where(dil)
    if not len(x):
        return None
    w, h = x.max()-x.min()+1, y.max()-y.min()+1
    a = max(0, int(np.floor(x.min()-.12*w)))
    b = max(0, int(np.floor(y.min()-.12*h)))
    c = min(rgb.shape[1], int(np.ceil(x.max()+1+.12*w)))
    d = min(rgb.shape[0], int(np.ceil(y.max()+1+.12*h)))
    rgb, dil = rgb[b:d, a:c], dil[b:d, a:c]
    if min(rgb.shape[:2]) < 8:
        return None
    background = cv2.GaussianBlur(rgb, (0, 0), sigmaX=max(2., .16*min(rgb.shape[:2])))
    alpha = cv2.GaussianBlur(dil.astype(np.float32), (0, 0), sigmaX=max(.7, rad*.65))
    alpha = np.maximum(alpha, dil.astype(np.float32))[..., None]
    return np.clip(alpha*rgb+(1-alpha)*background, 0, 255).astype(np.uint8)


def foreground_crop(image, anchor, xyz, pixels, located):
    """Stage 1c: lift-derived current-frame AABB, eligible point support, otherwise raw."""
    raw, box = raw_crop(image, anchor)
    info = dict(crop_source='raw_bbox', points=None, unique_pixels=None, mask_ratio=None,
                span_ratio=None, aabb=None,
                reason='missing_anchor' if raw is None else 'missing_cloud')
    if raw is None or xyz is None or pixels is None:
        return raw, info
    info.update(points=0, unique_pixels=0, reason='lift_unavailable')
    if located is None:
        return raw, info
    lo, hi = np.asarray(located['aabb'])
    inside = ((xyz >= lo) & (xyz <= hi)).all(axis=1)
    uv = pixels[inside]
    x0, y0, x1, y1 = box
    uv = uv[(uv[:, 0] >= x0) & (uv[:, 0] < x1) & (uv[:, 1] >= y0) & (uv[:, 1] < y1)]
    info.update(points=len(uv), unique_pixels=len(set(map(tuple, uv.tolist()))),
                aabb=located['aabb'], reason='sparse')
    if len(uv) < MIN_POINTS:
        return raw, info
    mask = np.zeros(image.shape[:2], np.uint8)
    for x, y in uv:
        cv2.circle(mask, (int(x), int(y)), 2, 1, -1)
    mask[:y0] = mask[y1:] = 0
    mask[:, :x0] = mask[:, x1:] = 0
    ys, xs = np.where(mask)
    if not len(xs):
        return raw, dict(info, reason='no_pixels')
    w, h = xs.max()-xs.min()+1, ys.max()-ys.min()+1
    area = (x1-x0)*(y1-y0)
    info.update(mask_ratio=float(mask.sum()/area), span_ratio=float(w*h/area),
                reason='insufficient_projection_extent')
    if (min(w, h) < MIN_EXTENT or info['mask_ratio'] < MIN_MASK_RATIO
            or info['span_ratio'] < MIN_SPAN_RATIO):
        return raw, info
    crop = tight_crop(image, mask, box)
    if crop is None:
        return raw, dict(info, reason='invalid_tight_crop')
    return crop, dict(info, crop_source='lidar_fg', reason='supported')


def attribute_vote(scores, target):
    if scores is None:
        return dict(scores=None, margin=None, verdict='NONE')
    margin = float(scores[target] - max(v for k, v in scores.items() if k != target))
    verdict = 'ACCEPT' if margin >= ATTRIBUTE_THETA else 'REJECT'
    return dict(scores=scores, margin=margin, verdict=verdict)


def combined_verdict(frames, query):
    """Shared archival and TaskManager verdict from the exact same six frame records."""
    if len(frames) != FRAME_COUNT:
        return dict(verdict='NO_EVIDENCE', category_verdict='NO_EVIDENCE',
                    attributes={}, failure_reason='category_no_evidence')
    cat = viewpoint_verdict(frames)
    result = dict(verdict=cat, category_verdict=cat, attributes={},
                  failure_reason=None if cat == 'ACCEPT' else
                  ('category_rejected' if cat == 'REJECT' else 'category_no_evidence'))
    if cat != 'ACCEPT':
        return result
    for dim, target in dimensions(query or {}).items():
        votes = [f.get('attribute_votes', {}).get(dim, {'margin': None, 'verdict': 'NONE'})
                 for f in frames]
        v = viewpoint_verdict(votes)
        result['attributes'][dim] = dict(target=target, verdict=v, s=viewpoint_score(votes))
    decision = [a['verdict'] for a in result['attributes'].values()]
    if 'REJECT' in decision:
        result.update(verdict='REJECT', failure_reason='attribute_rejected')
    elif 'NO_EVIDENCE' in decision:
        result.update(verdict='NO_EVIDENCE', failure_reason='attribute_no_evidence')
    return result


class Siglip:
    """Lazy shared FP16 model, local checkpoint and tokenizer only."""
    def __init__(self, config):
        os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
        import torch
        import open_clip
        from open_clip.tokenizer import HFTokenizer
        from PIL import Image
        self.torch, self.Image = torch, Image
        params = yaml.safe_load(Path(config).read_text())
        configured_model = (params['model'], params['tag'], params['precision'])
        if configured_model != ('ViT-B-16-SigLIP', 'webli', 'fp16'):
            raise ValueError('Stage 1c frozen model selection changed')
        weight, token = Path(params['weight_path']), Path(params['tokenizer_dir'])
        if not weight.is_file() or not token.is_dir():
            raise FileNotFoundError('Frozen local SigLIP checkpoint/tokenizer unavailable')
        if not torch.cuda.is_available():
            raise RuntimeError('SigLIP requires native CUDA, no CPU fallback')
        cfg = open_clip.get_pretrained_cfg(params['model'], params['tag'])
        self.model, _, self.pre = open_clip.create_model_and_transforms(
            params['model'], pretrained=str(weight), precision='fp16', device='cuda:0',
            pretrained_image=False, pretrained_text=False, image_mean=cfg['mean'],
            image_std=cfg['std'], image_interpolation=cfg['interpolation'],
            image_resize_mode=cfg['resize_mode'])
        self.model.eval()
        self.dtype = next(m for m in self.model.visual.modules()
                          if isinstance(m, torch.nn.Conv2d)).weight.dtype
        if self.dtype != torch.float16:
            raise RuntimeError('Frozen FP16 SigLIP not available')
        self.tokenize = HFTokenizer(str(token), context_length=64,
                                    clean='canonicalize', local_files_only=True)
        self.text = {}

    def score(self, category, requested, crops):
        torch = self.torch
        result = [{dim: None for dim in requested} for _ in crops]
        valid = [(i, im) for i, im in enumerate(crops)
                 if im is not None and min(im.shape[:2]) >= 8]
        if not valid:
            return result
        with torch.inference_mode():
            x = torch.stack([self.pre(self.Image.fromarray(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)))
                             for _, im in valid]).to(device='cuda:0', dtype=self.dtype)
            z = self.model.encode_image(x).float()
            z /= z.norm(dim=-1, keepdim=True)
            for dim in requested:
                key = (category, dim)
                words = DIMENSIONS[dim]
                if key not in self.text:
                    prompts = [f'a {w} {category}' for w in words]
                    t = self.model.encode_text(self.tokenize(prompts).to('cuda:0')).float()
                    self.text[key] = t / t.norm(dim=-1, keepdim=True)
                scores = (z @ self.text[key].T).cpu().numpy()
                for (index, _), row in zip(valid, scores):
                    result[index][dim] = dict(zip(words, map(float, row)))
        return result
