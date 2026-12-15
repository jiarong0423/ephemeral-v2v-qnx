window.QNX_REDO_DATA = {
  "generated_date": "2026-12-14",
  "platform": "QNX SDP 8.0.6 (procnto-smp-instr aarch64le, QEMU virt-7.2 TCG)",
  "onetake": {
    "tag": "ots_both_main",
    "neg_tag": "ots_both_neg",
    "secpol": "Car A + Car B BOTH secure (0 audited refusals)",
    "trials_passed": 18,
    "trials_total": 18,
    "net_echo": "500/500 (lost=0, dup=0)",
    "est_ms_median": 502,
    "est_ms_min": 476,
    "est_ms_max": 514,
    "onset_to_brake_median_ms": 508,
    "onset_to_brake_max_ms": 521,
    "dup_refused": 199,
    "entries_without_permit": 0,
    "neg_result": "0/2 judged (ONETAKE FAIL) \u2014 secpol blocks V2V UDP without network rules",
    "trials": [
      {
        "row": "dev_net_peer_stale",
        "trial": "0",
        "reason": "peer_stale",
        "onset_to_brake_ms": "511",
        "onset_to_safe_ms": "809"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "1",
        "reason": "peer_stale",
        "onset_to_brake_ms": "493",
        "onset_to_safe_ms": "782"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "2",
        "reason": "peer_stale",
        "onset_to_brake_ms": "514",
        "onset_to_safe_ms": "813"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "3",
        "reason": "peer_stale",
        "onset_to_brake_ms": "507",
        "onset_to_safe_ms": "796"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "4",
        "reason": "peer_stale",
        "onset_to_brake_ms": "501",
        "onset_to_safe_ms": "800"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "5",
        "reason": "peer_stale",
        "onset_to_brake_ms": "491",
        "onset_to_safe_ms": "789"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "6",
        "reason": "peer_stale",
        "onset_to_brake_ms": "521",
        "onset_to_safe_ms": "820"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "7",
        "reason": "peer_stale",
        "onset_to_brake_ms": "510",
        "onset_to_safe_ms": "810"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "8",
        "reason": "peer_stale",
        "onset_to_brake_ms": "517",
        "onset_to_safe_ms": "806"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "9",
        "reason": "peer_stale",
        "onset_to_brake_ms": "500",
        "onset_to_safe_ms": "789"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "10",
        "reason": "peer_stale",
        "onset_to_brake_ms": "515",
        "onset_to_safe_ms": "815"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "11",
        "reason": "peer_stale",
        "onset_to_brake_ms": "497",
        "onset_to_safe_ms": "795"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "12",
        "reason": "peer_stale",
        "onset_to_brake_ms": "497",
        "onset_to_safe_ms": "797"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "13",
        "reason": "peer_stale",
        "onset_to_brake_ms": "510",
        "onset_to_safe_ms": "800"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "14",
        "reason": "peer_stale",
        "onset_to_brake_ms": "506",
        "onset_to_safe_ms": "795"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "15",
        "reason": "peer_stale",
        "onset_to_brake_ms": "520",
        "onset_to_safe_ms": "810"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "16",
        "reason": "peer_stale",
        "onset_to_brake_ms": "512",
        "onset_to_safe_ms": "802"
      },
      {
        "row": "dev_net_peer_stale",
        "trial": "17",
        "reason": "peer_stale",
        "onset_to_brake_ms": "507",
        "onset_to_safe_ms": "805"
      }
    ],
    "verify_excerpt": [
      "# net_verify <local-path> pairs=1 trials=18 host_rehearsal=False thresholds={\"echo_sent\": 500, \"echo_lost_max\": 5, \"est_min_ms\": 380, \"est_max_ms\": 650, \"stop_after_kill_max_ms\": 100, \"nrx_pre_min\": 5, \"judged_share_min\": 0.8}",
      "CHECK ROW net_echo pair1 PASS sent=500 rcvd=500 lost=0 dup=0 fin_ack=1 server_fin=1",
      "CHECK T-DENOM PASS (0 problems)",
      "CHECK ROW net_peer_stale PASS planned=18 judged=18 (100%, need 80%) ok=18 flagged=0 not_judged={} | est_ms median=502 min=476 max=514 | harness onset->brake ms median=508 max=521 (includes the request's way to car A)",
      "FINDING NET-REPLAY EXERCISED: car B's gate refused 199 duplicated or reordered frames as 'dup' in 9 impaired trials (injected in B's receiver, after the real network); frames refused as late over all trials: 0",
      "CHECK NET-VERIFY PASS {\"net_echo\": [\"PASS\"], \"net_peer_stale\": \"PASS\"}",
      "CHECK ONETAKE trial 0 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 1 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 2 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 3 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 4 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 5 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 6 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 7 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 8 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 9 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 10 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale",
      "CHECK ONETAKE trial 11 PASS dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=peer_stale"
    ],
    "neg_excerpt": [
      "# net_verify <local-path> pairs=1 trials=2 host_rehearsal=False thresholds={\"echo_sent\": 500, \"echo_lost_max\": 5, \"est_min_ms\": 380, \"est_max_ms\": 650, \"stop_after_kill_max_ms\": 100, \"nrx_pre_min\": 5, \"judged_share_min\": 0.8}",
      "CHECK ROW net_echo pair1 PASS sent=500 rcvd=500 lost=0 dup=0 fin_ack=1 server_fin=1",
      "CHECK T-DENOM PASS (0 problems)",
      "CHECK ROW net_peer_stale INCONCLUSIVE planned=2 judged=0 (0%, need 80%) ok=0 flagged=0 not_judged={'car A shows no successful kill for this trial': 2}",
      "FINDING NET-REPLAY NOT EXERCISED: car B's gate refused 0 duplicated or reordered frames as 'dup' in 1 impaired trials (injected in B's receiver, after the real network); frames refused as late over all trials: 0",
      "CHECK NET-VERIFY INCONCLUSIVE {\"net_echo\": [\"PASS\"], \"net_peer_stale\": \"INCONCLUSIVE\"}",
      "CHECK ONETAKE trial 0 FAIL dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=-",
      "CHECK ONETAKE trial 1 FAIL dev_v2v_ttl=present entries=1 j24c=1,resv=devctl:granted,held=1,rev=-",
      "CHECK ONETAKE-CHAIN FAIL trials=2 dev_present=2 entered=2 procy_ok=0",
      "CHECK SECPOL-DENIALS PASS carA=0 carB=0"
    ]
  },
  "timerdelegate": {
    "tag": "timerdelegate_20261214",
    "boots": 3,
    "flag": "procnto-smp-instr -C0,253",
    "delegated_rate_range": [
      49.7,
      50.4
    ],
    "control_rate": 0.3,
    "writes_fail_total": 0,
    "boots_detail": [
      {
        "boot": 1,
        "cpu1_delegated": "4/4",
        "cpu0_delegated": "4/4",
        "delegated_min_rate": 49.7,
        "delegated_max_rate": 50.4,
        "stall_phases": [
          {
            "phase": 19,
            "dur_ms": 3024,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          }
        ],
        "writes_fail_total": 0,
        "end": {
          "active_after_600ms": 0,
          "total_evicted": 594,
          "max_evict_lateness_us": 26315,
          "sweeps": 3533,
          "writes_ok": 620,
          "writes_refused": 0,
          "phases": 21
        },
        "phases": [
          {
            "phase": 0,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 23236
          },
          {
            "phase": 1,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 23445
          },
          {
            "phase": 2,
            "dur_ms": 3020,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 23445
          },
          {
            "phase": 3,
            "dur_ms": 3014,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 4,
            "dur_ms": 3021,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 5,
            "dur_ms": 3014,
            "sweeps": 152,
            "rate_per_s": 50.4,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 6,
            "dur_ms": 3018,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 7,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 8,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 9,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 10,
            "dur_ms": 3021,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 11,
            "dur_ms": 3013,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 12,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 13,
            "dur_ms": 3016,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 14,
            "dur_ms": 3020,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 15,
            "dur_ms": 3016,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 16,
            "dur_ms": 3032,
            "sweeps": 152,
            "rate_per_s": 50.1,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 17,
            "dur_ms": 3013,
            "sweeps": 150,
            "rate_per_s": 49.8,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 18,
            "dur_ms": 3018,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 19,
            "dur_ms": 3024,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          },
          {
            "phase": 20,
            "dur_ms": 11675,
            "sweeps": 584,
            "rate_per_s": 50.0,
            "writes_ok": 100,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 26315
          }
        ]
      },
      {
        "boot": 2,
        "cpu1_delegated": "4/4",
        "cpu0_delegated": "4/4",
        "delegated_min_rate": 49.7,
        "delegated_max_rate": 50.3,
        "stall_phases": [
          {
            "phase": 19,
            "dur_ms": 3022,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27388
          }
        ],
        "writes_fail_total": 0,
        "end": {
          "active_after_600ms": 0,
          "total_evicted": 592,
          "max_evict_lateness_us": 37490,
          "sweeps": 3530,
          "writes_ok": 618,
          "writes_refused": 0,
          "phases": 21
        },
        "phases": [
          {
            "phase": 0,
            "dur_ms": 3022,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 19734
          },
          {
            "phase": 1,
            "dur_ms": 3015,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 22556
          },
          {
            "phase": 2,
            "dur_ms": 3021,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 3,
            "dur_ms": 3021,
            "sweeps": 152,
            "rate_per_s": 50.3,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 4,
            "dur_ms": 3018,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 5,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 6,
            "dur_ms": 3020,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 7,
            "dur_ms": 3018,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 8,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 9,
            "dur_ms": 3016,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 10,
            "dur_ms": 3016,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 11,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 12,
            "dur_ms": 3019,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 13,
            "dur_ms": 3014,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 14,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 15,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 16,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 17,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 25271
          },
          {
            "phase": 18,
            "dur_ms": 3018,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27388
          },
          {
            "phase": 19,
            "dur_ms": 3022,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27388
          },
          {
            "phase": 20,
            "dur_ms": 11660,
            "sweeps": 581,
            "rate_per_s": 49.8,
            "writes_ok": 100,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 37490
          }
        ]
      },
      {
        "boot": 3,
        "cpu1_delegated": "4/4",
        "cpu0_delegated": "4/4",
        "delegated_min_rate": 49.7,
        "delegated_max_rate": 50.1,
        "stall_phases": [
          {
            "phase": 17,
            "dur_ms": 3016,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          }
        ],
        "writes_fail_total": 0,
        "end": {
          "active_after_600ms": 0,
          "total_evicted": 590,
          "max_evict_lateness_us": 27341,
          "sweeps": 3536,
          "writes_ok": 618,
          "writes_refused": 0,
          "phases": 21
        },
        "phases": [
          {
            "phase": 0,
            "dur_ms": 3023,
            "sweeps": 151,
            "rate_per_s": 49.9,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 19964
          },
          {
            "phase": 1,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 19964
          },
          {
            "phase": 2,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 24544
          },
          {
            "phase": 3,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 24544
          },
          {
            "phase": 4,
            "dur_ms": 3020,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 24544
          },
          {
            "phase": 5,
            "dur_ms": 3013,
            "sweeps": 150,
            "rate_per_s": 49.8,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 24544
          },
          {
            "phase": 6,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 7,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 8,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 9,
            "dur_ms": 3014,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 10,
            "dur_ms": 3023,
            "sweeps": 151,
            "rate_per_s": 49.9,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 11,
            "dur_ms": 3015,
            "sweeps": 150,
            "rate_per_s": 49.8,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 12,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 13,
            "dur_ms": 3012,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 14,
            "dur_ms": 3017,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 15,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 16,
            "dur_ms": 3015,
            "sweeps": 150,
            "rate_per_s": 49.7,
            "writes_ok": 27,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 17,
            "dur_ms": 3016,
            "sweeps": 1,
            "rate_per_s": 0.3,
            "writes_ok": 25,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 18,
            "dur_ms": 3019,
            "sweeps": 151,
            "rate_per_s": 50.0,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 19,
            "dur_ms": 3015,
            "sweeps": 151,
            "rate_per_s": 50.1,
            "writes_ok": 26,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          },
          {
            "phase": 20,
            "dur_ms": 11754,
            "sweeps": 587,
            "rate_per_s": 49.9,
            "writes_ok": 100,
            "writes_fail": 0,
            "max_active": 3,
            "max_late_us": 27341
          }
        ]
      }
    ],
    "serial_excerpt": [
      "[TD] uname: QNX noname 8.0.0 2026/10/30-09:09:47EDT QEMU_virt aarch64le",
      "[TD] /dev/v2v_ttl present after 1s",
      "[SHED-PM] start: 10 cycles (8 with TimerDelegate, 2 without), hold 3000 ms",
      "[SHED-VEH] start: 72 s, one frame every 100 ms, TTL 300 ms, device /dev/v2v_ttl, event subscription handle=1",
      "[SHED-PM] cycle=0 cpu=1 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=1 cpu=0 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=2 cpu=1 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=3 cpu=0 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=4 cpu=1 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=5 cpu=0 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=6 cpu=1 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=7 cpu=0 delegate=1 pin=0 policy=0 delegate_rc=0 offline_rc=0 online_while_off=1 reclaim_rc=0 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=8 cpu=1 delegate=0 pin=0 policy=0 delegate_rc=-1000 offline_rc=0 online_while_off=1 reclaim_rc=-1000 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] cycle=9 cpu=0 delegate=0 pin=0 policy=0 delegate_rc=-1000 offline_rc=0 online_while_off=1 reclaim_rc=-1000 online_rc=0 online_after=2 trigger_off=0 trigger_on=0 done=1 result=CYCLE_DONE",
      "[SHED-PM] summary delegated cycles ok: cpu1=4/4 cpu0=4/4 first10_avg_ms=3033 last10_avg_ms=3033",
      "[SHED-VEH] phase=0 dur_ms=3019 sweeps=151 sweep_rate_per_s=50.0 writes_ok=27 writes_fail=0 max_active=3 max_late_so_far_us=23236",
      "[SHED-VEH] phase=1 dur_ms=3017 sweeps=151 sweep_rate_per_s=50.1 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=23445",
      "[SHED-VEH] phase=2 dur_ms=3020 sweeps=151 sweep_rate_per_s=50.0 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=23445",
      "[SHED-VEH] phase=3 dur_ms=3014 sweeps=151 sweep_rate_per_s=50.1 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=4 dur_ms=3021 sweeps=150 sweep_rate_per_s=49.7 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=5 dur_ms=3014 sweeps=152 sweep_rate_per_s=50.4 writes_ok=27 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=6 dur_ms=3018 sweeps=150 sweep_rate_per_s=49.7 writes_ok=25 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=7 dur_ms=3019 sweeps=151 sweep_rate_per_s=50.0 writes_ok=27 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=8 dur_ms=3019 sweeps=151 sweep_rate_per_s=50.0 writes_ok=25 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=9 dur_ms=3015 sweeps=151 sweep_rate_per_s=50.1 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=26315",
      "[SHED-VEH] phase=10 dur_ms=3021 sweeps=151 sweep_rate_per_s=50.0 writes_ok=26 writes_fail=0 max_active=3 max_late_so_far_us=26315"
    ]
  },
  "priority_inheritance": {
    "tag": "pi_secpol_20261214",
    "boots": 3,
    "secpol": "secure (role policy active)",
    "summary": {
      "tag": "pi_secpol_20261214",
      "boots": 3,
      "all_pass": true,
      "results": [
        {
          "secpol_ok": true,
          "pi_on": {
            "n": 300,
            "fail": 0,
            "client_prio": 40,
            "served_min": 40,
            "served_max": 40,
            "served_eq": 300,
            "p50_ms": 0.095,
            "p99_ms": 0.27,
            "max_ms": 0.353
          },
          "pi_off": {
            "n": 300,
            "fail": 2,
            "client_prio": 40,
            "served_min": 10,
            "served_max": 10,
            "served_eq": 0,
            "p50_ms": 79.89,
            "p99_ms": 1207.027,
            "max_ms": 1413.74
          },
          "p99_ratio_x": 4470.5,
          "pi_pass": true,
          "nopi_fail": true,
          "boot": 1
        },
        {
          "secpol_ok": true,
          "pi_on": {
            "n": 300,
            "fail": 0,
            "client_prio": 40,
            "served_min": 40,
            "served_max": 40,
            "served_eq": 300,
            "p50_ms": 0.12,
            "p99_ms": 0.722,
            "max_ms": 51.372
          },
          "pi_off": {
            "n": 300,
            "fail": 0,
            "client_prio": 40,
            "served_min": 10,
            "served_max": 10,
            "served_eq": 0,
            "p50_ms": 92.18,
            "p99_ms": 1134.996,
            "max_ms": 1821.016
          },
          "p99_ratio_x": 1572.0,
          "pi_pass": true,
          "nopi_fail": true,
          "boot": 2
        },
        {
          "secpol_ok": true,
          "pi_on": {
            "n": 300,
            "fail": 0,
            "client_prio": 40,
            "served_min": 40,
            "served_max": 40,
            "served_eq": 300,
            "p50_ms": 0.109,
            "p99_ms": 0.344,
            "max_ms": 479.581
          },
          "pi_off": {
            "n": 300,
            "fail": 0,
            "client_prio": 40,
            "served_min": 10,
            "served_max": 10,
            "served_eq": 0,
            "p50_ms": 92.832,
            "p99_ms": 1041.065,
            "max_ms": 1695.398
          },
          "p99_ratio_x": 3026.4,
          "pi_pass": true,
          "nopi_fail": true,
          "boot": 3
        }
      ]
    },
    "serial_excerpt": [
      "[BRAKE] mode secpol=secure",
      "J23B-SECPOL-FILE present",
      "# J23B process test bindir /system/bin logdir /tmp/j23b/pi_on tag pi_on mode secpol trials 2 timing 0 root 1 on 1 policy_model 0 neg 0x0",
      "J23B-PI base_planner_p5 n=100 fail=0 client_prio=5 served_prio=5..40 served_eq=80 p50_ns=188000 p99_ns=1978000 max_ns=4366000",
      "J23B-PI base_act_p40 n=300 fail=0 client_prio=40 served_prio=40..40 served_eq=300 p50_ns=397008 p99_ns=828992 max_ns=2393008",
      "J23B-PI load_act_p40 n=300 fail=0 client_prio=40 served_prio=40..40 served_eq=300 p50_ns=95008 p99_ns=270000 max_ns=352992",
      "J23B-PI load_planner_flood n=1348 fail=0 client_prio=5 served_prio=5..40 served_eq=1338 p50_ns=64000 p99_ns=46436000 max_ns=1491392000",
      "J23B-PI gate CHANNEL name=/dev/name/local/j23b_gate chid=1 flags=0x8 fixed_priority=0 base_prio=10",
      "J23B-PI model pi=1 base n=500 p99_us=60 max_us=60 served_eq_pct=100 | load n=500 p99_us=60 max_us=60 served_eq_pct=100",
      "CHECK J23B-PI PASS high-priority (40) requests served at 40, low-priority (5) requests never below 5: base_planner_p5 n=100 at_own_prio=80 (80%) min_served=5 p99=1978us; base_act_p40 n=300 at_own_prio=300 (100%) min_served=40 p99=828us; load_act_p40 n=300 at_own_prio=300 (100%) min_served=40 p99=270us; base p99 828 us, load p99 270 us (delay: J23B-PI-COMPARE against the fixed-priority control)",
      "# J23B process test bindir /system/bin logdir /tmp/j23b/pi_off tag pi_off mode secpol trials 2 timing 0 root 1 on 1 policy_model 0 neg 0x0",
      "J23B-PI base_planner_p5 n=100 fail=0 client_prio=5 served_prio=10..10 served_eq=0 p50_ns=520992 p99_ns=1183008 max_ns=2023008",
      "J23B-PI base_act_p40 n=300 fail=0 client_prio=40 served_prio=10..10 served_eq=0 p50_ns=436000 p99_ns=862000 max_ns=2300992",
      "J23B-PI load_act_p40 n=300 fail=2 client_prio=40 served_prio=10..10 served_eq=0 p50_ns=79890000 p99_ns=1207026992 max_ns=1413740000",
      "J23B-PI load_planner_flood n=3798 fail=0 client_prio=5 served_prio=10..10 served_eq=0 p50_ns=65008 p99_ns=508978992 max_ns=2749105008",
      "J23B-PI gate CHANNEL name=/dev/name/local/j23b_gate chid=1 flags=0x9 fixed_priority=1 base_prio=10",
      "J23B-PI model pi=1 base n=500 p99_us=60 max_us=60 served_eq_pct=100 | load n=500 p99_us=60 max_us=60 served_eq_pct=100",
      "CHECK J23B-PI FAIL high-priority (40) requests served at 40, low-priority (5) requests never below 5: base_planner_p5 n=100 at_own_prio=0 (0%) min_served=10 p99=1183us; base_act_p40 n=300 at_own_prio=0 (0%) min_served=10 p99=862us; load_act_p40 n=300 at_own_prio=0 (0%) min_served=10 p99=1207026us; base p99 862 us, load p99 1207026 us (delay: J23B-PI-COMPARE against the fixed-priority control)"
    ]
  },
  "brake_secpol": {
    "tag": "brake_secpol_20261214",
    "boots": 3,
    "secpol": "secure (3/3 boots verified)",
    "rows": {
      "gate_kill": {
        "n": 54,
        "braked": 54,
        "median_ms": 5.0,
        "min_ms": 2,
        "p95_ms": 9.0,
        "p99_ms": 10.5,
        "max_ms": 11,
        "safe_min_ms": 288,
        "safe_max_ms": 313,
        "reasons": [
          "gate_dead"
        ]
      },
      "dev_gate_kill": {
        "n": 54,
        "braked": 54,
        "median_ms": 8.0,
        "min_ms": 3,
        "p95_ms": 11.0,
        "p99_ms": 12.0,
        "max_ms": 12,
        "safe_min_ms": 293,
        "safe_max_ms": 312,
        "reasons": [
          "gate_dead"
        ]
      },
      "dev_resv_kill": {
        "n": 54,
        "braked": 54,
        "median_ms": 57.5,
        "min_ms": 5,
        "p95_ms": 98.7,
        "p99_ms": 107.2,
        "max_ms": 113,
        "safe_min_ms": 305,
        "safe_max_ms": 403,
        "reasons": [
          "resv_down"
        ]
      },
      "gate_kill_expiry": {
        "n": 54,
        "braked": 54,
        "median_ms": 449.5,
        "min_ms": 405,
        "p95_ms": 494.7,
        "p99_ms": 497.9,
        "max_ms": 499,
        "safe_min_ms": 494,
        "safe_max_ms": 600,
        "reasons": [
          "permit_expired"
        ]
      }
    },
    "trials_sample": [
      {
        "row": "gate_kill",
        "trial": "0",
        "reason": "gate_dead",
        "onset_to_brake_ms": "9",
        "onset_to_safe_ms": "298",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "1",
        "reason": "gate_dead",
        "onset_to_brake_ms": "5",
        "onset_to_safe_ms": "304",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "2",
        "reason": "gate_dead",
        "onset_to_brake_ms": "7",
        "onset_to_safe_ms": "297",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "3",
        "reason": "gate_dead",
        "onset_to_brake_ms": "8",
        "onset_to_safe_ms": "306",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "4",
        "reason": "gate_dead",
        "onset_to_brake_ms": "8",
        "onset_to_safe_ms": "307",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "5",
        "reason": "gate_dead",
        "onset_to_brake_ms": "7",
        "onset_to_safe_ms": "297",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "6",
        "reason": "gate_dead",
        "onset_to_brake_ms": "2",
        "onset_to_safe_ms": "301",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "7",
        "reason": "gate_dead",
        "onset_to_brake_ms": "6",
        "onset_to_safe_ms": "308",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "8",
        "reason": "gate_dead",
        "onset_to_brake_ms": "3",
        "onset_to_safe_ms": "291",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "9",
        "reason": "gate_dead",
        "onset_to_brake_ms": "3",
        "onset_to_safe_ms": "304",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "10",
        "reason": "gate_dead",
        "onset_to_brake_ms": "4",
        "onset_to_safe_ms": "302",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "11",
        "reason": "gate_dead",
        "onset_to_brake_ms": "3",
        "onset_to_safe_ms": "301",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "12",
        "reason": "gate_dead",
        "onset_to_brake_ms": "4",
        "onset_to_safe_ms": "305",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "13",
        "reason": "gate_dead",
        "onset_to_brake_ms": "3",
        "onset_to_safe_ms": "291",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "14",
        "reason": "gate_dead",
        "onset_to_brake_ms": "7",
        "onset_to_safe_ms": "310",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "15",
        "reason": "gate_dead",
        "onset_to_brake_ms": "6",
        "onset_to_safe_ms": "305",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "16",
        "reason": "gate_dead",
        "onset_to_brake_ms": "10",
        "onset_to_safe_ms": "310",
        "boot": "1"
      },
      {
        "row": "gate_kill",
        "trial": "17",
        "reason": "gate_dead",
        "onset_to_brake_ms": "3",
        "onset_to_safe_ms": "289",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "0",
        "reason": "permit_expired",
        "onset_to_brake_ms": "449",
        "onset_to_safe_ms": "540",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "1",
        "reason": "permit_expired",
        "onset_to_brake_ms": "406",
        "onset_to_safe_ms": "566",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "2",
        "reason": "permit_expired",
        "onset_to_brake_ms": "484",
        "onset_to_safe_ms": "542",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "3",
        "reason": "permit_expired",
        "onset_to_brake_ms": "432",
        "onset_to_safe_ms": "501",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "4",
        "reason": "permit_expired",
        "onset_to_brake_ms": "499",
        "onset_to_safe_ms": "557",
        "boot": "1"
      },
      {
        "row": "gate_kill_expiry",
        "trial": "5",
        "reason": "permit_expired",
        "onset_to_brake_ms": "436",
        "onset_to_safe_ms": "508",
        "boot": "1"
      }
    ],
    "serial_excerpt": [
      "[BRAKE] mode secpol=secure",
      "J23B-SECPOL-FILE present",
      "[BRAKE] programs: 2 trials=18",
      "[BRAKE] rows main='gate_kill gate_kill_expiry' aux='_none_' aux_trials=18 nottl_bin=ABSENT",
      "# J23B process test bindir /system/bin logdir /tmp/j23b/gate_kill tag gate_kill mode secpol trials 18 timing 0 root 1 on 1 policy_model 0 neg 0x0",
      "[PROC] gate_kill             X/-       trial 0 should 0 blocked 0 entries 0 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 9 detect->safe 290 onset->safe 298 detect->refuge -1 accepted 18 genuine 18 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/162/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -1 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 28 loop_p99_ms 13 prio gate/act/tick 66/65/66 death coiddeath death_ms 8 pos entries/mismatch/wo 0/0/0 kin 210",
      "[PROCY] gate_kill trial 0 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 1 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 1 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 5 detect->safe 300 onset->safe 304 detect->refuge 1320 accepted 34 genuine 34 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/160/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -1367 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 30 loop_p99_ms 14 prio gate/act/tick 66/65/66 death coiddeath death_ms 4 pos entries/mismatch/wo 1/0/0 kin 482",
      "[PROCY] gate_kill trial 1 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 0 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 2 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 1 fallback 1 (gate_dead) onset->brake 7 detect->safe 291 onset->safe 297 detect->refuge 2611 accepted 22 genuine 22 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/164/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -63 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 29 loop_p99_ms 13 prio gate/act/tick 66/65/66 death coiddeath death_ms 6 pos entries/mismatch/wo 1/0/0 kin 481",
      "[PROCY] gate_kill trial 2 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 0 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 3 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 8 detect->safe 300 onset->safe 306 detect->refuge 872 accepted 38 genuine 38 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/160/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -1771 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 29 loop_p99_ms 13 prio gate/act/tick 66/65/66 death coiddeath death_ms 6 pos entries/mismatch/wo 1/0/0 kin 478",
      "[PROCY] gate_kill trial 3 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 1 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 4 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 8 detect->safe 299 onset->safe 307 detect->refuge 2220 accepted 26 genuine 26 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/160/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -452 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 30 loop_p99_ms 13 prio gate/act/tick 66/65/66 death coiddeath death_ms 8 pos entries/mismatch/wo 1/0/0 kin 481",
      "[PROCY] gate_kill trial 4 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 0 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 5 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 7 detect->safe 291 onset->safe 297 detect->refuge 770 accepted 42 genuine 42 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/160/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -2164 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 27 loop_p99_ms 14 prio gate/act/tick 66/65/66 death coiddeath death_ms 6 pos entries/mismatch/wo 1/0/0 kin 507",
      "[PROCY] gate_kill trial 5 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 0 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 6 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 2 detect->safe 300 onset->safe 301 detect->refuge 1830 accepted 30 genuine 30 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/160/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -859 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 30 loop_p99_ms 13 prio gate/act/tick 66/65/66 death coiddeath death_ms 1 pos entries/mismatch/wo 1/0/0 kin 482",
      "[PROCY] gate_kill trial 6 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 0 resv - held 1 issue_pre 1 nocommit 0 lapse 0 renew_after 0 csig 0 round_ms -1 rpid 0 dev_gone 0 rev - hog_n 0 hog_ref 0 hog_min -1 hog_max -1 hprio 0 kill_dur 0 kill2 0 kill2_rc 0 dead_n 1 dead2_ms -1 fb_n 1 fb2_ms -1 fb2_reason - resumes 0 resume_wo 0 starts 1 restart_rc 0",
      "[PROC] gate_kill             X/-       trial 7 should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 fallback 1 (gate_dead) onset->brake 6 detect->safe 303 onset->safe 308 detect->refuge 1240 accepted 46 genuine 46 bad 0 injected 0 issued 1 gate_alive 0 peer ok/sent/dup/mac 0/162/0/0 rej veh/late/mac/epoch/dup 0/0/0/0/0 exited 0 occ issue/entry/revokes 0/0/0 fifo 0 planner_refused 0 forged_gate 0 pre_fallback 0 (last -, -1 ms before onset) in_fallback_at_onset 0 held_at_onset 1 revoked_after_onset 0 entry_ms -2562 overruns 0 stalled 0 legacy_fail 0 loop_max_ms 29 loop_p99_ms 14 prio gate/act/tick 66/65/66 death coiddeath death_ms 5 pos entries/mismatch/wo 1/0/0 kin 594"
    ]
  }
};
