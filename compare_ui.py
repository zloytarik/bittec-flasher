import time
import tkinter as tk
from tkinter import ttk


def read_fc_params_mavlink(conn, stop_event, timeout_total: float = 35.0) -> dict[str, tuple[float, int]]:
    while conn.recv_match(blocking=False) is not None:
        pass
    conn.mav.param_request_list_send(conn.target_system, conn.target_component)
    params: dict[str, tuple[float, int]] = {}
    total = 0
    deadline = time.time() + timeout_total
    last_rx = time.time()
    while time.time() < deadline:
        if stop_event.is_set():
            raise InterruptedError("Зупинено користувачем")
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.6)
        if msg is None:
            if params and (time.time() - last_rx) > 3.0:
                break
            continue
        last_rx = time.time()
        raw_id = msg.param_id
        if isinstance(raw_id, bytes):
            name = raw_id.decode("ascii", errors="ignore").rstrip("\x00").strip().upper()
        else:
            name = str(raw_id).rstrip("\x00").strip().upper()
        if name:
            params[name] = (float(msg.param_value), int(msg.param_type))
        cnt = int(getattr(msg, "param_count", 0))
        if 0 < cnt < 65535:
            total = cnt
        if total and len(params) >= total:
            break
    if not params:
        raise RuntimeError("Не вдалося зчитати параметри з контролера по MAVLink")
    return params


def open_compare_window(parent: tk.Tk, fw_cmp: dict, p_cmp: dict | None, lang: str = "ua") -> None:
    en = (lang == "en")
    win = tk.Toplevel(parent)
    win.title("Firmware & Parameters Comparison" if en else "Порівняння прошивки та параметрів")
    win.geometry("920x640")
    win.minsize(780, 480)

    st = fw_cmp["status"]
    fi, ci = fw_cmp["file"], fw_cmp["fc"]

    fc_git = (ci.get("git_hash") or "").strip().lower()
    file_git = (fi.get("git_hash") or "").strip().lower()
    fc_bid = ci.get("board_id")
    file_bid = fi.get("board_id")

    git_comparable = bool(fc_git and file_git)
    git_same = git_comparable and (fc_git[:8] == file_git[:8])
    bid_comparable = (fc_bid is not None) and (file_bid is not None)
    bid_same = bid_comparable and (int(fc_bid) == int(file_bid))

    mismatch_reasons = []
    if st == "mismatch":
        if bid_comparable and not bid_same:
            mismatch_reasons.append("different board_id" if en else "різна модель плати (board_id)")
        if git_comparable and not git_same:
            mismatch_reasons.append("different firmware / git hash" if en else "різна версія / git-хеш")
    reason_txt = f" ({', '.join(mismatch_reasons)})" if mismatch_reasons else ""

    banner_cfg = {
        "match": (
            "#dcfce7",
            "#166534",
            "\u2714 Firmware MATCHES (Flight Controller = Reference File on PC)"
            if en
            else "\u2714 Прошивки ЗБІГАЮТЬСЯ (на польотнику та в еталонному файлі на ПК однакова прошивка)",
        ),
        "mismatch": (
            "#fee2e2",
            "#991b1b",
            f"\u2716 Firmware DOES NOT MATCH{reason_txt}"
            if en
            else f"\u2716 Прошивки НЕ ЗБІГАЮТЬСЯ{reason_txt}",
        ),
        "no_file": (
            "#f1f5f9",
            "#334155",
            "\u2139 Reference firmware file on PC not selected"
            if en
            else "\u2139 Еталонний файл прошивки на ПК не обрано",
        ),
        "fc_unknown": (
            "#fef9c3",
            "#854d0e",
            "\u26a0 Could not read firmware version from Flight Controller"
            if en
            else "\u26a0 Не вдалося зчитати версію прошивки з польотника",
        ),
        "file_unknown": (
            "#fef9c3",
            "#854d0e",
            "\u26a0 Could not extract git hash from reference file"
            if en
            else "\u26a0 Не вдалося визначити git-хеш з еталонного файлу",
        ),
    }[st]

    fw_box = ttk.LabelFrame(
        win,
        text="Firmware Comparison: Flight Controller vs Reference File (PC)"
        if en
        else "Порівняння прошивки: Польотник vs Еталонний файл (на ПК)",
        padding=8,
    )
    fw_box.pack(fill="x", padx=10, pady=(10, 6))

    verdict = tk.Label(
        fw_box,
        text=banner_cfg[2],
        bg=banner_cfg[0],
        fg=banner_cfg[1],
        font=("Segoe UI", 10, "bold"),
        anchor="w",
        padx=10,
        pady=6,
        bd=1,
        relief="solid",
    )
    verdict.pack(fill="x", pady=(0, 8))

    grid = tk.Frame(fw_box, bg="#cbd5e1")
    grid.pack(fill="x")
    for col_i, w in enumerate((2, 1, 1, 1, 2)):
        grid.columnconfigure(col_i, weight=w)

    fw_headers = (
        ("Source", "Version", "Git hash", "Board ID", "File / Location")
        if en
        else ("Джерело", "Версія", "Git-хеш", "ID плати", "Файл / розташування")
    )
    for col_i, text in enumerate(fw_headers):
        tk.Label(
            grid,
            text=text,
            bg="#e2e8f0",
            fg="#0f172a",
            font=("Segoe UI", 9, "bold"),
            anchor="w",
            padx=8,
            pady=4,
        ).grid(row=0, column=col_i, sticky="nsew", padx=(0, 1), pady=(0, 1))

    def _cell_style(comparable: bool, is_same: bool):
        if not comparable:
            return ("#ffffff", "#1e293b", ("Consolas", 9))
        if is_same:
            return ("#dcfce7", "#166534", ("Consolas", 9, "bold"))
        return ("#fee2e2", "#991b1b", ("Consolas", 9, "bold"))

    git_bg, git_fg, git_font = _cell_style(git_comparable, git_same)
    bid_bg, bid_fg, bid_font = _cell_style(bid_comparable, bid_same)

    fw_rows = [
        (
            "Flight Controller (onboard)" if en else "Прошивка на польотнику",
            ci.get("version") or "?",
            ci.get("git_hash") or "?",
            str(fc_bid) if fc_bid is not None else "?",
            "Installed on board" if en else "Встановлена на борту",
        ),
        (
            "Reference file (on PC)" if en else "Еталонний файл (на ПК)",
            fi.get("version") or ("-" if not fi.get("present") else "?"),
            fi.get("git_hash") or ("-" if not fi.get("present") else "?"),
            str(file_bid) if file_bid is not None else ("-" if not fi.get("present") else "?"),
            fi.get("file_name") or ("Not selected" if en else "Не обрано"),
        ),
    ]

    for r_i, row_vals in enumerate(fw_rows, start=1):
        for c_i, val in enumerate(row_vals):
            if c_i == 0:
                bg, fg, fnt = "#f8fafc", "#0f172a", ("Segoe UI", 9, "bold")
            elif c_i == 2:
                bg, fg, fnt = git_bg, git_fg, git_font
            elif c_i == 3:
                bg, fg, fnt = bid_bg, bid_fg, bid_font
            else:
                bg, fg, fnt = "#ffffff", "#1e293b", ("Consolas", 9)
            tk.Label(
                grid,
                text=val,
                bg=bg,
                fg=fg,
                font=fnt,
                anchor="w",
                padx=8,
                pady=4,
            ).grid(row=r_i, column=c_i, sticky="nsew", padx=(0, 1), pady=(0, 1))

    if not p_cmp:
        tk.Label(
            win,
            text="Reference parameter file was not selected - firmware check only."
            if en
            else "Еталонний файл параметрів не обрано - виконано лише порівняння прошивки.",
            pady=20,
        ).pack()
        ttk.Button(win, text="Close" if en else "Закрити", command=win.destroy).pack(pady=10)
        return

    param_file_name = p_cmp.get("file_name") or ""
    if param_file_name:
        ttk.Label(
            win,
            text=(f"Reference parameter file (PC): {param_file_name}" if en else f"Еталонний файл параметрів (на ПК): {param_file_name}"),
            foreground="#1f5aa6",
            font=("Segoe UI", 9, "bold"),
        ).pack(anchor="w", padx=12, pady=(2, 2))

    c = p_cmp["counts"]
    same_all = sum(v["same"] for v in c.values())
    ctrl = ttk.Frame(win)
    ctrl.pack(fill="x", padx=10, pady=(0, 6))
    summary = (
        f"{'Main' if en else 'Основні'}: {c['main']['diff']} | SERVO*: {c['servo']['diff']} | "
        f"{'Calib' if en else 'Калібровки'}: {c['calib']['diff']} | "
        f"{'Read-Only' if en else 'Незмінні'}: {c['readonly']['diff']} | "
        f"{'Identical' if en else 'Однакові'}: {same_all}"
    )
    ttk.Label(ctrl, text=summary, font=("Segoe UI", 9, "bold")).pack(side="left")
    show_same = tk.BooleanVar(value=True)

    nb = ttk.Notebook(win)
    nb.pack(fill="both", expand=True, padx=10, pady=(0, 8))

    tabs_meta = [
        ("main", f"{'Main Diffs' if en else 'Основні відмінності'} ({c['main']['diff']})", "#fee2e2", "#991b1b"),
        ("servo", f"{'Servos SERVO*' if en else 'Сервоприводи SERVO*'} ({c['servo']['diff']})", "#e0e7ff", "#3730a3"),
        ("calib", f"{'Calibrations' if en else 'Калібровки'} ({c['calib']['diff']})", "#ffedd5", "#9a3412"),
        ("readonly", f"{'Read-Only / Fixed' if en else 'Незмінні / службові'} ({c['readonly']['diff']})", "#f1f5f9", "#475569"),
    ]
    trees = []
    cols = ("param", "fc", "file", "status")
    headers = (
        ("Parameter", "On Flight Controller", "Reference (PC file)", "Status")
        if en
        else ("Параметр", "На польотнику", "Еталон (файл на ПК)", "Статус")
    )

    for cat, title, bg_diff, fg_diff in tabs_meta:
        frame = ttk.Frame(nb)
        nb.add(frame, text=title)
        tree = ttk.Treeview(frame, columns=cols, show="headings")
        for col, hdr, w in zip(cols, headers, (230, 165, 175, 195)):
            tree.heading(col, text=hdr)
            tree.column(col, width=w, anchor="w" if col in ("param", "status") else "e")
        vsb = ttk.Scrollbar(frame, orient="vertical", command=tree.yview)
        tree.configure(yscrollcommand=vsb.set)
        tree.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        tree.tag_configure("diff", background=bg_diff, foreground=fg_diff)
        tree.tag_configure("missing_fc", background="#fef3c7", foreground="#92400e")
        tree.tag_configure("same", background="#ffffff", foreground="#888888")
        trees.append((cat, tree))

    status_lbl = {
        "diff": "Differs" if en else "Відрізняється",
        "missing_fc": "Missing on FC" if en else "Відсутній на польотнику",
        "same": "Identical" if en else "Однаковий",
    }

    def _populate():
        inc_same = show_same.get()
        for cat, tree in trees:
            tree.delete(*tree.get_children())
            for r in p_cmp["rows"]:
                if r["category"] != cat:
                    continue
                if r["status"] == "same" and not inc_same:
                    continue
                fv = "-" if r["fc_val"] is None else f"{r['fc_val']:g}"
                tree.insert(
                    "",
                    "end",
                    values=(r["name"], fv, f"{r['file_val']:g}", status_lbl[r["status"]]),
                    tags=(r["status"],),
                )

    ttk.Checkbutton(
        ctrl,
        text="Show identical (gray)" if en else "Показувати однакові (сірим)",
        variable=show_same,
        command=_populate,
    ).pack(side="right")
    _populate()

    ttk.Button(win, text="Close" if en else "Закрити", command=win.destroy).pack(pady=(0, 10))