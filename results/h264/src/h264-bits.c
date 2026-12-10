// H.264 header bit writer (see include/h264-bits.h).
#include "h264-bits.h"

void h264_bw_init(h264_bw_t *w, uint8_t *buf, unsigned cap) {
    w->p = buf; w->cap = cap; w->bits = 0; w->overflow = 0;
    for(unsigned i = 0; i < cap; i++)
        buf[i] = 0;
}

void h264_bw_u(h264_bw_t *w, unsigned n, uint32_t v) {
    for(int i = (int)n - 1; i >= 0; i--) {
        if(w->bits / 8 >= w->cap) {
            w->overflow = 1;
            return;
        }
        if((v >> i) & 1)
            w->p[w->bits / 8] |= 0x80 >> (w->bits % 8);
        w->bits++;
    }
}

// 9.1: codeNum v is written as M zeros, 1, then the M low bits of v+1.
void h264_bw_ue(h264_bw_t *w, uint32_t v) {
    uint32_t x = v + 1;
    unsigned m = 0;
    while((x >> (m + 1)) != 0)
        m++;
    h264_bw_u(w, m, 0);
    h264_bw_u(w, m + 1, x);
}

void h264_bw_trailing(h264_bw_t *w) {
    h264_bw_u(w, 1, 1);
    while(w->bits % 8)
        h264_bw_u(w, 1, 0);
}

unsigned h264_bw_bytes(const h264_bw_t *w) { return (w->bits + 7) / 8; }

void h264_bw_se(h264_bw_t *w, int32_t v) {
    h264_bw_ue(w, v > 0 ? 2 * (uint32_t)v - 1 : 2 * (uint32_t)(-v));   // 9.1.1, Table 9-3
}

// 7.4.1: within the NAL (after the 4-byte start code) no 00 00 0x (x <= 3).
static int needs_epb(const uint8_t *out, unsigned n) {
    for(unsigned i = 6; i < n; i++)
        if(out[i - 2] == 0 && out[i - 1] == 0 && out[i] <= 3)
            return 1;
    return 0;
}

unsigned h264_pps_annexb(uint8_t *out, unsigned cap, unsigned init_qp) {
    h264_bw_t w;
    h264_bw_init(&w, out, cap);
    h264_bw_u(&w, 32, 1);           // start code
    h264_bw_u(&w, 1, 0);            // forbidden_zero_bit
    h264_bw_u(&w, 2, 3);            // nal_ref_idc
    h264_bw_u(&w, 5, 8);            // nal_unit_type 8: PPS (7.3.2.2)
    h264_bw_ue(&w, 0);              // pic_parameter_set_id
    h264_bw_ue(&w, 0);              // seq_parameter_set_id
    h264_bw_u(&w, 1, 0);            // entropy_coding_mode_flag: CAVLC
    h264_bw_u(&w, 1, 0);            // bottom_field_pic_order_in_frame_present_flag
    h264_bw_ue(&w, 0);              // num_slice_groups_minus1
    h264_bw_ue(&w, 0);              // num_ref_idx_l0_default_active_minus1
    h264_bw_ue(&w, 0);              // num_ref_idx_l1_default_active_minus1
    h264_bw_u(&w, 1, 0);            // weighted_pred_flag
    h264_bw_u(&w, 2, 0);            // weighted_bipred_idc
    h264_bw_se(&w, (int32_t)init_qp - 26);   // pic_init_qp_minus26
    h264_bw_se(&w, 0);              // pic_init_qs_minus26
    h264_bw_se(&w, 0);              // chroma_qp_index_offset
    h264_bw_u(&w, 1, 1);            // deblocking_filter_control_present_flag
    h264_bw_u(&w, 1, 0);            // constrained_intra_pred_flag
    h264_bw_u(&w, 1, 0);            // redundant_pic_cnt_present_flag
    h264_bw_trailing(&w);
    unsigned n = h264_bw_bytes(&w);
    return w.overflow || needs_epb(out, n) ? 0 : n;
}

unsigned h264_idr_slice_header(uint8_t *out, unsigned cap, unsigned idr_pic_id) {
    h264_bw_t w;
    h264_bw_init(&w, out, cap);
    h264_bw_u(&w, 32, 1);           // start code
    h264_bw_u(&w, 1, 0);            // forbidden_zero_bit
    h264_bw_u(&w, 2, 3);            // nal_ref_idc
    h264_bw_u(&w, 5, 5);            // nal_unit_type 5: IDR slice (7.3.3)
    h264_bw_ue(&w, 0);              // first_mb_in_slice
    h264_bw_ue(&w, 7);              // slice_type 7: I, all slices of the picture
    h264_bw_ue(&w, 0);              // pic_parameter_set_id
    h264_bw_u(&w, 4, 0);            // frame_num, u(log2_max_frame_num = 4)
    h264_bw_ue(&w, idr_pic_id);     // idr_pic_id (POC type 2: no POC fields)
    h264_bw_u(&w, 1, 0);            // no_output_of_prior_pics_flag (dec_ref_pic_marking)
    h264_bw_u(&w, 1, 0);            // long_term_reference_flag
    h264_bw_se(&w, 0);              // slice_qp_delta: QP = pic_init_qp
    h264_bw_ue(&w, 0);              // disable_deblocking_filter_idc
    h264_bw_se(&w, 0);              // slice_alpha_c0_offset_div2
    h264_bw_se(&w, 0);              // slice_beta_offset_div2
    if(w.overflow || needs_epb(out, h264_bw_bytes(&w)))
        return 0;
    return w.bits;
}

unsigned h264_p_slice_header(uint8_t *out, unsigned cap, unsigned frame_num) {
    h264_bw_t w;
    h264_bw_init(&w, out, cap);
    h264_bw_u(&w, 32, 1);           // start code
    h264_bw_u(&w, 1, 0);            // forbidden_zero_bit
    h264_bw_u(&w, 2, 2);            // nal_ref_idc: kept as a reference
    h264_bw_u(&w, 5, 1);            // nal_unit_type 1: non-IDR slice (7.3.3)
    h264_bw_ue(&w, 0);              // first_mb_in_slice
    h264_bw_ue(&w, 5);              // slice_type 5: P, all slices of the picture
    h264_bw_ue(&w, 0);              // pic_parameter_set_id
    h264_bw_u(&w, 4, frame_num);    // frame_num, u(log2_max_frame_num = 4)
                                    // (POC type 2: no POC fields)
    h264_bw_u(&w, 1, 0);            // num_ref_idx_active_override_flag: 1 ref (PPS)
    h264_bw_u(&w, 1, 0);            // ref_pic_list_modification_flag_l0 (7.3.3.1)
    h264_bw_u(&w, 1, 0);            // adaptive_ref_pic_marking_mode_flag (7.3.3.3): sliding window
    h264_bw_se(&w, 0);              // slice_qp_delta: QP = pic_init_qp
    h264_bw_ue(&w, 0);              // disable_deblocking_filter_idc
    h264_bw_se(&w, 0);              // slice_alpha_c0_offset_div2
    h264_bw_se(&w, 0);              // slice_beta_offset_div2
    if(w.overflow || needs_epb(out, h264_bw_bytes(&w)))
        return 0;
    return w.bits;
}

unsigned h264_sps_annexb(uint8_t *out, unsigned cap, unsigned w_mbs, unsigned h_mbs,
                         unsigned level) {
    h264_bw_t w;
    h264_bw_init(&w, out, cap);
    h264_bw_u(&w, 32, 1);           // start code 00 00 00 01 (Annex B.1)
    h264_bw_u(&w, 1, 0);            // forbidden_zero_bit
    h264_bw_u(&w, 2, 3);            // nal_ref_idc
    h264_bw_u(&w, 5, 7);            // nal_unit_type 7: SPS
    h264_bw_u(&w, 8, 66);           // profile_idc: Baseline
    h264_bw_u(&w, 8, 0xC0);         // constraint_set0_flag, constraint_set1_flag, reserved 0
    h264_bw_u(&w, 8, level);        // level_idc
    h264_bw_ue(&w, 0);              // seq_parameter_set_id
    h264_bw_ue(&w, 0);              // log2_max_frame_num_minus4
    h264_bw_ue(&w, 2);              // pic_order_cnt_type
    h264_bw_ue(&w, 1);              // max_num_ref_frames
    h264_bw_u(&w, 1, 0);            // gaps_in_frame_num_value_allowed_flag
    h264_bw_ue(&w, w_mbs - 1);      // pic_width_in_mbs_minus1
    h264_bw_ue(&w, h_mbs - 1);      // pic_height_in_map_units_minus1
    h264_bw_u(&w, 1, 1);            // frame_mbs_only_flag
    h264_bw_u(&w, 1, 1);            // direct_8x8_inference_flag
    h264_bw_u(&w, 1, 0);            // frame_cropping_flag
    h264_bw_u(&w, 1, 0);            // vui_parameters_present_flag
    h264_bw_trailing(&w);
    unsigned n = h264_bw_bytes(&w);
    if(w.overflow)
        return 0;
    return needs_epb(out, n) ? 0 : n;
}
