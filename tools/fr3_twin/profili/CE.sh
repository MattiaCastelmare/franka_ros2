#!/usr/bin/env bash
# FR3 twin only. Preserve the exact order of the v75CE ROS overrides.
(
    set -eu
    cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
    : "${1:?pass a new run prefix}" "${2:?pass a new version}"
    export GRASP_SIM_COMPACT=1
    export BRAIN_PLUS='-p search_quiet_s:=0.8 -p grasp_q7_max_rad:=2.2 -p rot_omega:=6.5 -p grasp_settle_s:=0.10 -p rot_omega:=7.0 -p grasp_pad_track_max_m:=0.020 -p grasp_commit_n:=4 -p grasp_descend_wait_m:=0.043 -p hand_lateral_tol_m:=0.008 -p grasp_align_deg:=9.0 -p grasp_commit_abs_pad_s:=0.55 -p grasp_pad_track_s:=0.45 -p grasp_keep_s:=1.3 -p grasp_switch_n:=6 -p grasp_commit_n:=3 -p grasp_keep_s:=1.6 -p grasp_early_yaw_tau_s:=0.30 -p search_quiet_s:=0.5 -p grasp_view_back_m:=0.042 -p grasp_search_limit_s:=5.0 -p grasp_search_limit_s:=5.55 -p hand_arrival_extra_s:=0.55 -p hand_abort_rise_m:=0.075 -p grasp_switch_pad_m:=0.028 -p grasp_switch_pad_after:=1'
    export FR3_PROFILE=seconda_vista
    export POSE_PLUS='-p rules_turn_w:=1.2 -p rules_reach_w:=0.6 -p rules_margin_w:=0.85 -p rules_settle_s:=0.18 -p rules_release_margin_m:=0.012 -p thumb_gap_m:=0.025 -p rules_hand_prefer_m:=0.015 -p rules_middle_w:=1.2 -p rules_tilt_w:=1.4 -p rules_live_guard:=true -p rules_k:=16 -p rules_retry_s:=0.4 -p rules_face_w:=0.25 -p rules_margin_w:=1.3 -p rules_pad_offset_w:=0.25 -p rules_turn_w:=0.8 -p rules_retry_s:=0.3 -p rules_track_prior:=true -p rules_bone_margin_m:=0.009 -p rules_still_m:=0.020 -p rules_cross_delay_s:=0.6 -p rules_hand_prefer_m:=0.018 -p rules_rim_reserve_m:=0.016 -p rules_retry_s:=0.25 -p rules_face_w:=0.85 -p rules_pad_offset_w:=0.55 -p rules_flat_tilt_deg:=45.0'
    export GRASP_SIM_GRASP_FORCE_N=35
    export GRASP_SIM_FEASIBLE=1
    export GRASP_SIM_LOCKSTEP_FAST=1
    # Optional, independent changes to the CE baseline for the 20 + 48 audit.
    audit=(--campione48)
    case "${3:-CE}" in
        CE) audit=() ;;
        CS) POSE_PLUS+=' -p rules_low_tilt_w:=3.2 -p rules_mid_tilt:=true' ;;
        adattiva)
            POSE_PLUS+=' -p rules_adaptive:=true'
            BRAIN_PLUS+=' -p grasp_source_votes:=true' ;;
        # 18/12: the node's two rankings without the brain's source votes (v94CU never descended in 4/8 offers)
        adattiva_sola) POSE_PLUS+=' -p rules_adaptive:=true' ;;
        multivista) POSE_PLUS+=' -p rules_multiview:=true' ;;
        # 18/12 evening: combinations of the three variants that improved group a (CS 12/16, CV 11/16, CUa 12/16; CE 9/16)
        # 18/12 21:40: the release sweep blocks every left SIDE fist grasp (even with a true-fist finger model); test the measured 0 N instead
        RM0) POSE_PLUS+=' -p rules_release_margin_m:=0.0' ;;
        RM0_CS) POSE_PLUS+=' -p rules_release_margin_m:=0.0 -p rules_low_tilt_w:=3.2 -p rules_mid_tilt:=true' ;;
        RM0_CUa) POSE_PLUS+=' -p rules_release_margin_m:=0.0 -p rules_adaptive:=true' ;;
        # 18/12 23:00: left SIDE fists keep almost no grasp after the palm-side filter (70 deg, vertical within 20): widen the vertical cone
        # 18/12 night: any combination from the night queue (risultati/tempo7/coda_notte.txt), frozen by screening.py like the others
        custom) POSE_PLUS+=" ${VAR_POSE:-}"; BRAIN_PLUS+=" ${VAR_BRAIN:-}" ;;
        PT45) POSE_PLUS+=' -p palm_top_deg:=45.0' ;;
        PT60) POSE_PLUS+=' -p palm_top_deg:=60.0' ;;
        RM4) POSE_PLUS+=' -p rules_release_margin_m:=0.004' ;;
        CS_CV) POSE_PLUS+=' -p rules_low_tilt_w:=3.2 -p rules_mid_tilt:=true -p rules_multiview:=true' ;;
        CV_CUa) POSE_PLUS+=' -p rules_multiview:=true -p rules_adaptive:=true' ;;
        CS_CV_CUa) POSE_PLUS+=' -p rules_low_tilt_w:=3.2 -p rules_mid_tilt:=true -p rules_multiview:=true -p rules_adaptive:=true' ;;
        robusta) POSE_PLUS+=' -p rules_path_margin_m:=0.002' ;;
        *) echo "Unknown CE variant" >&2; exit 2 ;;
    esac
    python3 -u tools/fr3_twin/analisi/screening.py "$1" "$2" "${audit[@]}"
)
