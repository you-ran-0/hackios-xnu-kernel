#!/usr/bin/env python3
"""Apply c2q performance + Control Center alpha patches to iola1999 tools/mesa/air/.

1. Read-only NIR uniform_extents() (ported from b1ackm4x 75bd72a) to bound
   constant-buffer uploads in bind_stage() to bytes actually read by each
   specialized shader (override: ANNIBALE_FULL_UBO=1).
2. Guard MTLLoadActionDontCare / storeActionDontCare discard calls on partial
   scissored draws (Control Center rectangular alpha corruption suspect;
   override: ANNIBALE_KEEP_DONTCARE=0 or ANNIBALE_FORCE_KEEP_ALL=1).
"""
import re
import sys
from pathlib import Path

UNIFORM_EXTENTS_HELPER = """
/* Read-only conservative UBO byte extent scan (ported from b1ackm4x 75bd72a).
 * Bounds constant-buffer uploads without mutating finalized NIR. */
static void
rwa_uniform_extents(const nir_shader *nir, unsigned extent[PIPE_MAX_CONSTANT_BUFFERS])
{
   for (unsigned i = 0; i < PIPE_MAX_CONSTANT_BUFFERS; i++)
      extent[i] = 0;
   if (!nir)
      return;
   nir_foreach_function_impl(impl, (nir_shader *)nir) {
      nir_foreach_block(block, impl) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            const nir_intrinsic_instr *load = nir_instr_as_intrinsic(instr);
            bool is_ubo = load->intrinsic == nir_intrinsic_load_ubo;
            bool is_vec4 = load->intrinsic == nir_intrinsic_load_ubo_vec4;
            if (!is_ubo && !is_vec4)
               continue;
            if (!nir_src_is_const(load->src[0])) {
               for (unsigned i = 0; i < PIPE_MAX_CONSTANT_BUFFERS; i++)
                  extent[i] = UINT_MAX;
               return;
            }
            unsigned slot = nir_src_as_uint(load->src[0]);
            if (slot >= PIPE_MAX_CONSTANT_BUFFERS)
               continue;
            if (!nir_src_is_const(load->src[1])) {
               extent[slot] = UINT_MAX;
               continue;
            }
            uint64_t off = nir_src_as_uint(load->src[1]);
            if (is_vec4)
               off *= 16u;
            uint64_t bytes = ((uint64_t)load->def.num_components * load->def.bit_size + 7u) / 8u;
            uint64_t end = (off + bytes + 15u) & ~15ULL;
            if (end == 0)
               end = 16u;
            if (end > UINT_MAX)
               end = UINT_MAX;
            extent[slot] = MAX2(extent[slot], (unsigned)end);
         }
      }
   }
}

static bool
rwa_full_ubo_env(void)
{
   static int cached = -1;
   if (cached < 0) {
      const char *e = getenv("ANNIBALE_FULL_UBO");
      cached = (e && e[0] == '1') ? 1 : 0;
   }
   return cached != 0;
}

static int
rwa_keep_dontcare_env(void)
{
   static int cached = -1;
   if (cached < 0) {
      const char *f = getenv("ANNIBALE_FORCE_KEEP_ALL");
      if (f && f[0] == '1')
         cached = 2;
      else {
         const char *e = getenv("ANNIBALE_KEEP_DONTCARE");
         cached = (e && e[0] == '0') ? 0 : 1;
      }
   }
   return cached;
}

static int
rwa_cc_trace_env(void)
{
   static int cached = -1;
   if (cached < 0) {
      const char *e = getenv("ANNIBALE_CC_TRACE");
      cached = (e && e[0] != '\\0' && e[0] != '0') ? 1 : 0;
   }
   return cached;
}
"""


def find_file_with(air_dir: Path, pattern: str) -> Path:
    hits = []
    for p in sorted(air_dir.iterdir()):
        if p.suffix in (".c", ".h", ".inc") and p.is_file():
            if pattern in p.read_text(encoding="utf-8", errors="replace"):
                hits.append(p)
    assert len(hits) == 1, f"expected 1 file matching {pattern!r}, got {[x.name for x in hits]}"
    return hits[0]


def must_replace(path: Path, old: str, new: str, label: str) -> None:
    s = path.read_text(encoding="utf-8")
    cnt = s.count(old)
    assert cnt == 1, f"{path.name}: {label}: expected 1 match, got {cnt}"
    path.write_text(s.replace(old, new, 1), encoding="utf-8")
    print(f"PATCHED {path.name}: {label}")


def main() -> None:
    air_dir = Path(sys.argv[1]).resolve()
    assert air_dir.is_dir(), f"missing {air_dir}"

    # 1. Add ubo_extent arrays to struct rwa_compute, struct rwa_render, struct rwa_vertex_cso_entry
    comp_f = find_file_with(air_dir, "struct rwa_compute {")
    must_replace(
        comp_f,
        "   bool compare_sampler[RWA_MAX_TEXTURES];",
        "   bool compare_sampler[RWA_MAX_TEXTURES];\n   unsigned ubo_extent[PIPE_MAX_CONSTANT_BUFFERS];",
        "rwa_compute.ubo_extent",
    )

    rend_f = find_file_with(air_dir, "struct rwa_render {")
    must_replace(
        rend_f,
        "   bool frag_compare_sampler[RWA_MAX_TEXTURES];",
        "   bool frag_compare_sampler[RWA_MAX_TEXTURES];\n   unsigned frag_ubo_extent[PIPE_MAX_CONSTANT_BUFFERS];",
        "rwa_render.frag_ubo_extent",
    )
    must_replace(
        rend_f,
        "   bool vert_compare_sampler[RWA_MAX_TEXTURES];",
        "   bool vert_compare_sampler[RWA_MAX_TEXTURES];\n   unsigned vert_ubo_extent[PIPE_MAX_CONSTANT_BUFFERS];",
        "rwa_render.vert_ubo_extent",
    )

    vcso_f = find_file_with(air_dir, "struct rwa_vertex_cso_entry {")
    s_vc = vcso_f.read_text(encoding="utf-8")
    if "vert_compare_sampler[RWA_MAX_TEXTURES];" in s_vc:
        must_replace(
            vcso_f,
            "   bool vert_compare_sampler[RWA_MAX_TEXTURES];",
            "   bool vert_compare_sampler[RWA_MAX_TEXTURES];\n   unsigned vert_ubo_extent[PIPE_MAX_CONSTANT_BUFFERS];",
            "rwa_vertex_cso_entry.vert_ubo_extent",
        )
        has_vcso_ext = True
    else:
        has_vcso_ext = False

    # 1b. Forward-declare rwa_uniform_extents before air_metal_compute.inc
    am_f = air_dir / "air_metal.c"
    must_replace(
        am_f,
        '#include "air_metal_compute.inc"',
        "static void rwa_uniform_extents(const nir_shader *nir, unsigned extent[PIPE_MAX_CONSTANT_BUFFERS]);\n"
        '#include "air_metal_compute.inc"',
        "forward-declare rwa_uniform_extents before air_metal_compute.inc",
    )

    # 2. Inject helper + update bind_stage signature and AIR_RESOURCE_CONSTANT_BUFFER upload clamp
    bind_f = air_dir / "air_metal_bind.inc"
    must_replace(
        bind_f,
        "static int\nbind_stage(struct rwa_device *device, mesa_shader_stage stage,\n"
        "           const struct air_shader_info *info, const struct rwa_slot *slots, void **own_sampler,\n"
        "           const bool *compare_sampler, const struct rwa_yuv_key *yuv,\n"
        "           const struct rwa_bindings *bindings, const struct rwa_buffer_bind *table,\n"
        "           unsigned table_count, const char *name, struct rwa_bound *bound, char *why,\n"
        "           size_t why_size)",
        UNIFORM_EXTENTS_HELPER
        + "\nstatic int\nbind_stage(struct rwa_device *device, mesa_shader_stage stage,\n"
        "           const struct air_shader_info *info, const struct rwa_slot *slots, void **own_sampler,\n"
        "           const bool *compare_sampler, const unsigned *ubo_extent, const struct rwa_yuv_key *yuv,\n"
        "           const struct rwa_bindings *bindings, const struct rwa_buffer_bind *table,\n"
        "           unsigned table_count, const char *name, struct rwa_bound *bound, char *why,\n"
        "           size_t why_size)",
        "bind_stage signature + rwa_uniform_extents helper",
    )

    must_replace(
        bind_f,
        "         size_t left = b->size - MIN2(b->size, boffset);\n"
        "         /*\n"
        "          * The buffer and Metal's own offset when 16 divides the offset, and otherwise a\n"
        "          * copy of the block the shader declares, which freedreno uploads to a 64-byte\n"
        "          * aligned place. The A830 reads a UBO at a base that is not a multiple of 16 from\n"
        "          * the wrong place: in rounds render64 to render68, RenderBox draws whose uniforms\n"
        "          * sat at such offsets drew nothing, and the same pipelines at multiples of 16\n"
        "          * (736, 1216, 2352, not all multiples of the 64 freedreno advertises) drew.\n"
        "          *\n"
        "          * The copy is air.buffer_size bytes and reads the processor's mapping, so a block\n"
        "          * the GPU wrote earlier in the same submission would be read before that work has\n"
        "          * run. Copying at every offset 64 does not divide was measured at 221 us a bind\n"
        "          * when it was the rule here before, which is why the threshold is 16.\n"
        "          */\n"
        "         struct pipe_constant_buffer cb = {\n"
        "            .buffer = b->res,\n"
        "            .buffer_offset = (unsigned)boffset,\n"
        "            .buffer_size = (unsigned)left,\n"
        "         };\n"
        "         if (boffset % MIN2(device->ubo_offset_align, 16) != 0 && b->map) {\n"
        "            cb.buffer = NULL;\n"
        "            cb.buffer_offset = 0;\n"
        "            cb.user_buffer = (const uint8_t *)b->map + boffset;\n"
        "            cb.buffer_size = (unsigned)MIN2(left, r->size ? r->size : 65536);\n"
        "         }",
        "         size_t left = b->size - MIN2(b->size, boffset);\n"
        "         size_t limit = left;\n"
        "         if (ubo_extent && !rwa_full_ubo_env() && r->slot < PIPE_MAX_CONSTANT_BUFFERS) {\n"
        "            unsigned ext = ubo_extent[r->slot];\n"
        "            if (ext == 0u)\n"
        "               break;\n"
        "            limit = MIN2(left, (size_t)ext);\n"
        "         }\n"
        "         struct pipe_constant_buffer cb = {\n"
        "            .buffer = b->res,\n"
        "            .buffer_offset = (unsigned)boffset,\n"
        "            .buffer_size = (unsigned)limit,\n"
        "         };\n"
        "         if (boffset % MIN2(device->ubo_offset_align, 16) != 0 && b->map) {\n"
        "            cb.buffer = NULL;\n"
        "            cb.buffer_offset = 0;\n"
        "            cb.user_buffer = (const uint8_t *)b->map + boffset;\n"
        "            cb.buffer_size = (unsigned)MIN2(limit, r->size ? r->size : 65536);\n"
        "         }",
        "bind_stage UBO extent clamping",
    )

    # 3. Compute extents at shader creation
    rc_f = air_dir / "air_metal_render_create.inc"
    must_replace(
        rc_f,
        "   slot_shapes(fs, render->frag_slots, render->frag_compare_sampler);",
        "   slot_shapes(fs, render->frag_slots, render->frag_compare_sampler);\n"
        "   rwa_uniform_extents(fs, render->frag_ubo_extent);",
        "frag_ubo_extent scan",
    )
    must_replace(
        rc_f,
        "         slot_shapes(vs, render->vert_slots, render->vert_compare_sampler);",
        "         slot_shapes(vs, render->vert_slots, render->vert_compare_sampler);\n"
        "         rwa_uniform_extents(vs, render->vert_ubo_extent);",
        "vert_ubo_extent scan",
    )
    if has_vcso_ext:
        must_replace(
            rc_f,
            "         memcpy(render->vert_compare_sampler, vcso_cached->vert_compare_sampler,\n"
            "                sizeof(render->vert_compare_sampler));",
            "         memcpy(render->vert_compare_sampler, vcso_cached->vert_compare_sampler,\n"
            "                sizeof(render->vert_compare_sampler));\n"
            "         memcpy(render->vert_ubo_extent, vcso_cached->vert_ubo_extent,\n"
            "                sizeof(render->vert_ubo_extent));",
            "vcso_cached copy vert_ubo_extent",
        )
        # Also populate vcso entry when inserted
        s_vc = vcso_f.read_text(encoding="utf-8")
        ins_pat = re.search(r"memcpy\(entry->vert_compare_sampler,\s*[^;]+;", s_vc)
        if ins_pat:
            must_replace(
                vcso_f,
                ins_pat.group(0),
                ins_pat.group(0) + "\n   memcpy(entry->vert_ubo_extent, vert_ubo_extent, sizeof(entry->vert_ubo_extent));",
                "vcso insert copy vert_ubo_extent",
            )
            # Check caller signature if it passes vert_compare_sampler
            rc_s = rc_f.read_text(encoding="utf-8")
            rc_s2, nsub = re.subn(
                r"(render->vert_compare_sampler,\s*fetched\);)",
                "render->vert_compare_sampler, render->vert_ubo_extent, fetched);",
                rc_s,
            )
            if nsub == 1:
                rc_f.write_text(rc_s2, encoding="utf-8")
                s_vc = vcso_f.read_text(encoding="utf-8")
                s_vc2, nsub2 = re.subn(
                    r"(const bool \*vert_compare_sampler,\s*unsigned fetched)",
                    "const bool *vert_compare_sampler, const unsigned *vert_ubo_extent, unsigned fetched",
                    s_vc,
                )
                if nsub2 == 1:
                    vcso_f.write_text(s_vc2, encoding="utf-8")
                else:
                    # Revert cleanly to fallback UINT_MAX on cache hit
                    rc_f.write_text(rc_s, encoding="utf-8")
                    s_vc3 = re.sub(
                        r"\n   memcpy\(entry->vert_ubo_extent, vert_ubo_extent, sizeof\(entry->vert_ubo_extent\)\);",
                        "",
                        s_vc,
                    )
                    vcso_f.write_text(s_vc3, encoding="utf-8")
                    rc_s3 = rc_f.read_text(encoding="utf-8").replace(
                        "         memcpy(render->vert_ubo_extent, vcso_cached->vert_ubo_extent,\n"
                        "                sizeof(render->vert_ubo_extent));",
                        "         for (unsigned ui = 0; ui < PIPE_MAX_CONSTANT_BUFFERS; ui++)\n"
                        "            render->vert_ubo_extent[ui] = UINT_MAX;",
                    )
                    rc_f.write_text(rc_s3, encoding="utf-8")
                    print("FALLBACK: vcso_cached sets vert_ubo_extent=UINT_MAX")
        else:
            rc_s3 = rc_f.read_text(encoding="utf-8").replace(
                "         memcpy(render->vert_ubo_extent, vcso_cached->vert_ubo_extent,\n"
                "                sizeof(render->vert_ubo_extent));",
                "         for (unsigned ui = 0; ui < PIPE_MAX_CONSTANT_BUFFERS; ui++)\n"
                "            render->vert_ubo_extent[ui] = UINT_MAX;",
            )
            rc_f.write_text(rc_s3, encoding="utf-8")
            print("FALLBACK: vcso_cached sets vert_ubo_extent=UINT_MAX (no memcpy site)")
    else:
        must_replace(
            rc_f,
            "         memcpy(render->vert_compare_sampler, vcso_cached->vert_compare_sampler,\n"
            "                sizeof(render->vert_compare_sampler));",
            "         memcpy(render->vert_compare_sampler, vcso_cached->vert_compare_sampler,\n"
            "                sizeof(render->vert_compare_sampler));\n"
            "         for (unsigned ui = 0; ui < PIPE_MAX_CONSTANT_BUFFERS; ui++)\n"
            "            render->vert_ubo_extent[ui] = UINT_MAX;",
            "vcso_cached safe UINT_MAX",
        )

    cm_f = air_dir / "air_metal_compute.inc"
    must_replace(
        cm_f,
        "   slot_shapes(compute->nir, compute->slots, compute->compare_sampler);",
        "   slot_shapes(compute->nir, compute->slots, compute->compare_sampler);\n"
        "   rwa_uniform_extents(compute->nir, compute->ubo_extent);",
        "compute.ubo_extent scan",
    )

    # 4. Pass ubo_extent at all 3 bind_stage call sites
    rd_f = air_dir / "air_metal_render_draw.inc"
    must_replace(
        rd_f,
        "                  render->frag_compare_sampler, &fyuv,",
        "                  render->frag_compare_sampler, render->frag_ubo_extent, &fyuv,",
        "draw frag bind_stage",
    )
    must_replace(
        rd_f,
        "                  render->vert_compare_sampler, &vyuv,",
        "                  render->vert_compare_sampler, render->vert_ubo_extent, &vyuv,",
        "draw vert bind_stage",
    )

    disp_f = air_dir / "air_metal_dispatch.inc"
    must_replace(
        disp_f,
        "                  compute->compare_sampler, &yuv,",
        "                  compute->compare_sampler, compute->ubo_extent, &yuv,",
        "compute bind_stage",
    )

    # 5a. Guard fbfetch DontCare zero-clear on partial scissored draws (preserving initial_zero)
    #     + optional ANNIBALE_CC_TRACE=1 partial-scissor diagnostic logger
    must_replace(
        rd_f,
        "   unsigned fbfetch_zero =\n"
        "      rwa_fbfetch_dontcare_mask(draw->color_count, draw->discard, draw->clear_color != NULL,\n"
        "                                render->finfo.fbfetch_targets) & ~redirect_mask;\n"
        "   fbfetch_zero |= initial_zero;\n"
        "   clear_bound_attachments(pipe, draw);\n"
        "   if (fbfetch_zero)\n"
        "      clear_fbfetch_dontcare_attachments(pipe, draw, fbfetch_zero);",
        "   int keep_mode = rwa_keep_dontcare_env();\n"
        "   bool partial_scissor = draw->scissor != NULL &&\n"
        "      (draw->scissor[0] != 0 || draw->scissor[1] != 0 || draw->scissor[2] < w || draw->scissor[3] < h);\n"
        "   bool keep_contents = (keep_mode == 2) || (keep_mode == 1 && partial_scissor);\n"
        "   unsigned fbfetch_dc =\n"
        "      rwa_fbfetch_dontcare_mask(draw->color_count, draw->discard, draw->clear_color != NULL,\n"
        "                                render->finfo.fbfetch_targets) & ~redirect_mask;\n"
        "   unsigned fbfetch_zero = (keep_contents ? 0u : fbfetch_dc) | initial_zero;\n"
        "   if (unlikely(partial_scissor && rwa_cc_trace_env())) {\n"
        "      static unsigned cc_logged = 0;\n"
        "      if (cc_logged < 128u) {\n"
        "         cc_logged++;\n"
        "         printf(\"rwa_cc_trace #%u: %ux%u sc=(%u,%u,%u,%u) disc=%#x fb_tgt=%#x fbdc=%#x init0=%#x ovw=%u redir=%#x ncb=%u clr=%u keep=%u\\n\",\n"
        "                cc_logged, w, h, draw->scissor[0], draw->scissor[1], draw->scissor[2], draw->scissor[3],\n"
        "                draw->discard, render->finfo.fbfetch_targets, fbfetch_dc, initial_zero,\n"
        "                overwrite ? 1u : 0u, redirect_mask, draw->color_count,\n"
        "                draw->clear_color != NULL ? 1u : 0u, keep_contents ? 1u : 0u);\n"
        "         fflush(stdout);\n"
        "      }\n"
        "   }\n"
        "   clear_bound_attachments(pipe, draw);\n"
        "   if (fbfetch_zero)\n"
        "      clear_fbfetch_dontcare_attachments(pipe, draw, fbfetch_zero);",
        "guard partial-scissor fbfetch dontCare clear + ANNIBALE_CC_TRACE",
    )

    # 5b. Guard MTLLoadActionDontCare / storeActionDontCare discard on partial scissored draws
    must_replace(
        rd_f,
        "         unsigned undefined = device->software ? 0 : draw->discard & 0xffu & ~redirect_mask & ~fbfetch_zero;\n"
        "         /* Bit 8 is a coverage proof, not DontCare. fd6 consumes it only\n"
        "          * after program lookup succeeds and the draw has been emitted. */\n"
        "         if (overwrite && !(redirect_mask & 1u))\n"
        "            undefined |= 1u << PIPE_MAX_COLOR_BUFS;\n"
        "         if (undefined)\n"
        "            fd_cbufs_undefined(pipe, undefined);\n"
        "         pipe->draw_vbo(pipe, &info, 0, NULL, &sc, 1);\n"
        "         if (undefined)\n"
        "            fd_cbufs_undefined(pipe, 0);\n"
        "         if ((draw->discard >> 16) != 0 && !device->software)\n"
        "            fd_cbufs_discard(pipe, draw->discard >> 16 & 0xffu & ~redirect_mask, draw->discard >> 24 & 1u);",
        "         unsigned undefined = (device->software || keep_contents) ? 0 : draw->discard & 0xffu & ~redirect_mask & ~fbfetch_zero;\n"
        "         /* Bit 8 is a coverage proof, not DontCare. fd6 consumes it only\n"
        "          * after program lookup succeeds and the draw has been emitted. */\n"
        "         if (overwrite && !(redirect_mask & 1u) && !keep_contents)\n"
        "            undefined |= 1u << PIPE_MAX_COLOR_BUFS;\n"
        "         if (undefined)\n"
        "            fd_cbufs_undefined(pipe, undefined);\n"
        "         pipe->draw_vbo(pipe, &info, 0, NULL, &sc, 1);\n"
        "         if (undefined)\n"
        "            fd_cbufs_undefined(pipe, 0);\n"
        "         if ((draw->discard >> 16) != 0 && !device->software && !keep_contents)\n"
        "            fd_cbufs_discard(pipe, draw->discard >> 16 & 0xffu & ~redirect_mask, draw->discard >> 24 & 1u);",
        "guard partial-scissor dontCare discards (31f21d6)",
    )

    # 6. Fix Control Center rectangular alpha corruption on Adreno 650 (fb_read CCU/UCHE barrier)
    fd6_draw = air_dir.parents[1] / "gallium" / "drivers" / "freedreno" / "a6xx" / "fd6_draw.cc"
    assert fd6_draw.is_file(), f"missing {fd6_draw}"
    must_replace(
        fd6_draw,
        "   if (unlikely(emit.fs->fb_read) && !ctx->batch->prev_draw_read_fb) {\n"
        "      ctx->batch->barrier |= FD6_FLUSH_CCU_COLOR | FD6_INVALIDATE_CACHE;\n"
        "      if (CHIP >= A8XX)\n"
        "         ctx->batch->barrier |= FD6_INVALIDATE_CCHE;\n"
        "   }",
        "   static int c2q_fb_read_once = -1;\n"
        "   if (unlikely(c2q_fb_read_once < 0)) {\n"
        "      const char *e = getenv(\"ANNIBALE_FB_READ_ONCE\");\n"
        "      c2q_fb_read_once = (e && e[0] == '1') ? 1 : 0;\n"
        "   }\n"
        "   if (unlikely(emit.fs->fb_read) && (!c2q_fb_read_once || !ctx->batch->prev_draw_read_fb)) {\n"
        "      ctx->batch->barrier |= FD6_FLUSH_CCU_COLOR | FD6_INVALIDATE_CACHE;\n"
        "      if (CHIP >= A8XX)\n"
        "         ctx->batch->barrier |= FD6_INVALIDATE_CCHE;\n"
        "   }",
        "flush CCU/UCHE on every fb_read draw for A650 (ANNIBALE_FB_READ_ONCE=1 to restore)",
    )

    # Check if air_metal_bind.inc uses any un-included symbol (e.g. UINT_MAX) -> fine, stdint/limits included
    print("ALL_AIR_PATCHES_OK")


if __name__ == "__main__":
    main()
