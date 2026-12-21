"""Fixed-shape GPU execution for the YOPO Swin-L HouseCat6D model only."""
import torch
from mmcv.ops.multi_scale_deform_attn import (
    MultiScaleDeformableAttention, MultiScaleDeformableAttnFunction)
from contextlib import ExitStack
from unittest.mock import patch


def _attend(module, query, key=None, value=None, identity=None, query_pos=None,
            key_padding_mask=None, reference_points=None, spatial_shapes=None,
            level_start_index=None, **kwargs):
    """Batch-first, unpadded CUDA inference. Shapes checked before recording."""
    if not module.batch_first or key_padding_mask is not None:
        raise ValueError('Only unpadded, batch-first attention is supported')
    values = query if value is None else value
    skip = query if identity is None else identity
    q = query if query_pos is None else query + query_pos
    heads, levels, samples = module.num_heads, module.num_levels, module.num_points
    shape = (*q.shape[:2], heads, levels, samples)
    offsets = module.sampling_offsets(q).reshape(*shape, 2)
    weights = module.attention_weights(q).reshape(*shape[:3], -1).softmax(-1).view(*shape)
    center = reference_points[:, :, None, :, None, :2]
    if reference_points.shape[-1] == 2:
        positions = center + offsets / spatial_shapes.flip(1)[None, None, None, :, None, :]
    else:
        extent = reference_points[:, :, None, :, None, 2:]
        positions = center + offsets / samples * extent * .5
    v = module.value_proj(values).reshape(*values.shape[:2], heads, -1)
    attn = MultiScaleDeformableAttnFunction.apply(
        v, spatial_shapes, level_start_index, positions, weights, module.im2col_step)
    return skip + module.output_proj(attn)


class Graph:
    def __init__(self, net, inputs, samples):
        if net.training or inputs.shape[0] != 1:
            raise ValueError('expected a single evaluation image')
        self.x = inputs.clone()
        eager = net._forward(inputs, samples)
        feat = net.extract_feat(inputs)
        enc, dec = net.pre_transformer(feat, samples)
        if enc['feat_mask'] is not None:
            raise ValueError('image padding is not supported')
        shape = enc['spatial_shapes']
        if int(shape.prod(1).sum()) != enc['feat'].shape[1]:
            raise ValueError('invalid feature map geometry')
        ref = net.encoder.get_encoder_reference_points(
            shape, enc['valid_ratios'], device=inputs.device)
        _, boxes = net.gen_encoder_output_proposals(enc['feat'], None, shape)
        invalid = ~boxes.isfinite().all(-1, keepdim=True)
        self.constants = enc, dec, ref, boxes, invalid

        def forward():
            features = net.extract_feat(self.x)
            memory = torch.cat([f.flatten(2).transpose(1, 2) for f in features], dim=1)
            for layer in net.encoder.layers:
                memory = layer(query=memory, query_pos=enc['feat_pos'],
                               reference_points=ref, key_padding_mask=None, **dec)
            # At inference, the auxiliary encoder pose branches are discarded.
            head = net.bbox_head
            layer = net.decoder.num_layers
            mem = net.memory_trans_norm(net.memory_trans_fc(memory.masked_fill(invalid, 0.)))
            rank = head.cls_branches[layer](mem).max(-1).values
            coords = head.reg_branches[layer](mem) + boxes
            idx = rank.topk(net.num_queries, dim=1).indices
            initial = coords.gather(1, idx[..., None].expand(-1, -1, 4)).sigmoid()
            hidden = net.forward_decoder(query=net.query_embedding.weight[None],
                                         memory=memory, reference_points=initial,
                                         dn_mask=None, **dec)
            return head(hidden['hidden_states'], hidden['references'])

        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with ExitStack() as stack:
            for m in net.modules():
                if isinstance(m, MultiScaleDeformableAttention):
                    stack.enter_context(patch.object(m, 'forward', _attend.__get__(m)))
            with torch.cuda.stream(stream):
                for _ in range(2):
                    current = forward()
            torch.cuda.current_stream().wait_stream(stream)
            if not all(torch.equal(a, b) for a, b in zip(eager, current)):
                raise ValueError(f'graph differs: {[(a-b).abs().max().item() for a,b in zip(eager,current)]}')
            self.graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph, stream=stream):
                self.result = forward()
        check = self(inputs)
        if not all(torch.equal(a, b) for a, b in zip(eager, check)):
            raise ValueError('CUDA graph replay check failed')

    def __call__(self, inputs):
        if inputs.shape != self.x.shape:
            raise ValueError('input shape changed')
        self.x.copy_(inputs)
        self.graph.replay()
        return self.result
