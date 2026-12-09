/* ==========================================================================
   Isaac Sim 6.2.0 carb.settings 完全ガイド 共通 JS（オフライン完結・v2）
   - 統一スティッキーナビ描画＆アクティブ表示（07_verification.html 含む）
   - 自然な日本語のページ内目次（ScrollSpy / data-toc 優先）自動構築
   - 短いコードチップ（extension.toml 等）の途中改行禁止＆長いスラッシュパスの安全な区切り折り返し
   - 注釈（[1] 等）のホバーツールチップ自動付与
   - コードブロック「コピー」ボタン（1.5秒「コピー済み」表示）
   - SVG クリック連動インスペクタ共通エンジン（2×2 はみ出し防止・1キー1行・検証リンク対応）
   - 双方向 data-ref ホバースポットライト＆クリック移動＋元位置復帰ボタン
   ========================================================================== */
(function () {
  "use strict";

  const NAV_PAGES = [
    { id: "index", href: "index.html", label: "トップ" },
    { id: "01", href: "01_architecture.html", label: "01 仕組みと優先順" },
    { id: "02", href: "02_runtime_lifecycle.html", label: "02 効く時期とUI" },
    { id: "03", href: "03_performance_sync.html", label: "03 性能と描画同期" },
    { id: "04", href: "04_handson_howto.html", label: "04 演習とレシピ" },
    { id: "05", href: "05_cheatsheet.html", label: "05 早見表" },
    { id: "06", href: "06_dump_viewer.html", label: "06 設定ビューア" },
    { id: "07", href: "07_verification.html", label: "07 検証と根拠" }
  ];

  function escHtml(str) {
    return String(str == null ? "" : str)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;")
      .replace(/'/g, "&#39;");
  }

  function formatBreakableCodeHtml(str) {
    const raw = String(str == null ? "" : str);
    // スラッシュ・ドット・カンマ位置でのみ折り返し候補 <wbr> を入れ、単語途中の不自然な1文字落ちを防ぐ
    return escHtml(raw)
      .replace(/\//g, "/<wbr>")
      .replace(/\./g, ".<wbr>")
      .replace(/,/g, ",<wbr>");
  }

  function copyText(text, btn) {
    const done = function () {
      if (!btn) return;
      const orig = btn.dataset.origLabel || btn.textContent;
      btn.dataset.origLabel = orig;
      btn.textContent = "コピー済み";
      btn.classList.add("is-copied");
      clearTimeout(btn._copyTimer);
      btn._copyTimer = setTimeout(function () {
        btn.textContent = orig;
        btn.classList.remove("is-copied");
      }, 1500);
    };

    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).then(done).catch(function () {
        fallbackCopy(text);
        done();
      });
    } else {
      fallbackCopy(text);
      done();
    }
  }

  function fallbackCopy(text) {
    const ta = document.createElement("textarea");
    ta.value = text;
    ta.style.position = "fixed";
    ta.style.left = "-9999px";
    document.body.appendChild(ta);
    ta.select();
    try {
      document.execCommand("copy");
    } catch (e) {
      // ignore
    }
    document.body.removeChild(ta);
  }

  /* 1. 統一スティッキーナビ描画・ハイライト */
  function initNav() {
    const host = document.getElementById("site-nav");
    if (!host) return;
    const current = host.dataset.current || detectPageId();
    const linksHtml = NAV_PAGES.map(function (p) {
      const cls = "nav-link" + (p.id === current ? " is-active" : "");
      return '<a class="' + cls + '" href="' + p.href + '">' + escHtml(p.label) + "</a>";
    }).join("");

    host.className = "site-nav";
    host.innerHTML =
      '<div class="site-nav-inner">' +
        '<a class="site-brand" href="index.html">' +
          '<span class="site-brand-dot" aria-hidden="true"></span>' +
          '<span>Isaac Sim 6.2.0 carb.settings ガイド</span>' +
        "</a>" +
        '<nav class="site-nav-links" aria-label="サイト全体ナビゲーション">' +
          linksHtml +
        "</nav>" +
      "</div>";
  }

  function detectPageId() {
    const file = (location.pathname.split("/").pop() || "index.html").toLowerCase();
    for (let i = 0; i < NAV_PAGES.length; i++) {
      if (NAV_PAGES[i].href.toLowerCase() === file) return NAV_PAGES[i].id;
    }
    return "index";
  }

  /* 2. ページ内目次（ScrollSpy / data-toc 属性を優先して自然な日本語を表示） */
  function initToc() {
    const toc = document.getElementById("page-toc");
    const main = document.querySelector("main.page-main");
    if (!toc || !main) return;
    const headings = Array.from(main.querySelectorAll("h2[id], h3[id]")).filter(function (h) {
      return h.dataset.tocSkip !== "true";
    });
    if (headings.length === 0) return;

    const listHtml = headings.map(function (h) {
      const isSub = h.tagName === "H3";
      let text = (h.dataset.toc || "").trim();
      if (!text) {
        const clone = h.cloneNode(true);
        clone.querySelectorAll(".badge, .status-badge, .ref-badge, .exp-badge, sup.fn").forEach(function (b) { b.remove(); });
        text = (clone.textContent || h.textContent || "").replace(/\s+/g, " ").trim();
      }
      return '<li><a href="#' + escHtml(h.id) + '" class="' + (isSub ? "is-sub" : "") + '" data-toc-id="' + escHtml(h.id) + '">' + escHtml(text) + "</a></li>";
    }).join("");

    toc.innerHTML = '<div class="page-toc-title">このページの目次</div><ul class="toc-list">' + listHtml + "</ul>";

    const links = Array.from(toc.querySelectorAll("a[data-toc-id]"));
    function updateActive() {
      const offset = 115;
      let activeId = headings[0].id;
      for (let i = 0; i < headings.length; i++) {
        if (headings[i].getBoundingClientRect().top <= offset) {
          activeId = headings[i].id;
        }
      }
      links.forEach(function (a) {
        a.classList.toggle("is-active", a.dataset.tocId === activeId);
      });
    }

    window.addEventListener("scroll", updateActive, { passive: true });
    updateActive();
  }

  /* 3. インライン code / .code-chip の改行最適化
        - 短いファイル名・識別子（extension.toml, user.config.json 等）は nowrap 維持
        - 長いスラッシュ区切りパスや長い呼び出し式のみ区切り文字位置で安全に折り返す */
  function initCodeChipWrapping() {
    document.querySelectorAll("code:not(pre code), .code-chip").forEach(function (el) {
      if (el.dataset.wrapProcessed) return;
      el.dataset.wrapProcessed = "1";
      // data-exact-target を持つ要素は完全一致検証を壊さないようテキスト構造を維持しつつクラスのみ制御
      const txt = el.textContent || "";
      const isLongOrPath = txt.length > 26 || (txt.indexOf("/") !== -1 && txt.length > 16) || txt.indexOf(" ") !== -1;
      if (isLongOrPath) {
        el.classList.add("is-breakable-code");
        if (!el.hasAttribute("data-exact-target") && el.children.length === 0) {
          el.innerHTML = formatBreakableCodeHtml(txt);
        }
      }
    });
  }

  /* 4. 注釈リンク（a.fn-ref）へ同一ページ脚注テキストのホバープレビューを自動付与 */
  function initFootnoteTooltips() {
    document.querySelectorAll("a.fn-ref[href^='#']").forEach(function (a) {
      if (a.title) return;
      const targetId = a.getAttribute("href").slice(1);
      const li = document.getElementById(targetId);
      if (li) {
        a.title = (li.textContent || "").replace(/\s+/g, " ").replace(/↩.*$/, "").trim();
      }
    });
  }

  /* 5. コードブロック自動コピーボタン */
  function initCopyButtons() {
    document.querySelectorAll(".code-block").forEach(function (block) {
      const pre = block.querySelector("pre");
      if (!pre) return;
      let btn = block.querySelector(".copy-btn");
      if (!btn) {
        let head = block.querySelector(".code-block-head");
        if (!head) {
          head = document.createElement("div");
          head.className = "code-block-head";
          const lang = block.dataset.lang || "code";
          head.innerHTML = "<span>" + escHtml(lang) + "</span>";
          block.insertBefore(head, pre);
        }
        btn = document.createElement("button");
        btn.type = "button";
        btn.className = "copy-btn";
        btn.textContent = "コピー";
        head.appendChild(btn);
      }
      if (!btn.dataset.bound) {
        btn.dataset.bound = "1";
        btn.addEventListener("click", function () {
          copyText(pre.textContent || "", btn);
        });
      }
    });
  }

  /* 6. クリック連動インスペクタ共通エンジン（1キー1行・2×2グリッド・検証リンク対応） */
  function initInspector(cfg) {
    const svg = document.getElementById(cfg.svgId);
    const panel = document.getElementById(cfg.inspectorId);
    if (!svg || !panel || !cfg.items) return null;

    const nodes = Array.from(svg.querySelectorAll("[data-node]"));
    const items = cfg.items;

    function render(nodeId) {
      const item = items[nodeId];
      if (!item) return;

      nodes.forEach(function (el) {
        const isSel = el.dataset.node === nodeId;
        el.classList.toggle("is-selected", isSel);
        el.setAttribute("aria-pressed", isSel ? "true" : "false");
      });

      panel.dataset.accent = item.accent || "blue";

      const badgeHtml = item.badge
        ? '<span class="badge ' + escHtml(item.badgeClass || "badge-exp") + '">' + escHtml(item.badge) + "</span>"
        : "";
      const statusHtml = item.status
        ? '<span class="status-badge ' + escHtml(item.statusClass || "status-confirmed") + '">' + escHtml(item.status) + "</span>"
        : "";
      const verifyHtml = item.verifyHref
        ? '<a class="verify-ref" href="' + escHtml(item.verifyHref) + '">' + escHtml(item.verifyLabel || "検証と根拠 ↗") + "</a>"
        : "";

      const metaCards = [];
      if (item.keys && item.keys.length) {
        const keyLis = item.keys.map(function (k) {
          const breakable = k.length > 18 || k.indexOf("/") !== -1;
          return '<li><span class="code-chip' + (breakable ? " is-breakable-code" : "") + '">' + formatBreakableCodeHtml(k) + "</span></li>";
        }).join("");
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">関連する設定キー</span><ul class="key-list">' + keyLis + "</ul></div>");
      }
      if (item.behavior || item.measurement) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">実際の挙動</span>' + escHtml(item.behavior || item.measurement) + "</div>");
      }
      if (item.pitfall) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">注意点・対処法</span>' + escHtml(item.pitfall) + "</div>");
      }
      if (item.source) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">定義・参照箇所</span>' + formatBreakableCodeHtml(item.source) + "</div>");
      }

      panel.innerHTML =
        '<div class="inspector-head">' +
          badgeHtml +
          '<h4 class="inspector-title">' + escHtml(item.title) + "</h4>" +
          statusHtml +
          verifyHtml +
        "</div>" +
        '<p class="inspector-body">' + escHtml(item.summary) + "</p>" +
        (metaCards.length ? '<div class="inspector-meta">' + metaCards.join("") + "</div>" : "");
    }

    nodes.forEach(function (el) {
      el.classList.add("svg-node");
      if (!el.hasAttribute("tabindex")) el.setAttribute("tabindex", "0");
      if (!el.hasAttribute("role")) el.setAttribute("role", "button");
      el.addEventListener("click", function () {
        render(el.dataset.node);
      });
      el.addEventListener("keydown", function (ev) {
        if (ev.key === "Enter" || ev.key === " ") {
          ev.preventDefault();
          render(el.dataset.node);
        }
      });
    });

    if (cfg.defaultId && items[cfg.defaultId]) {
      render(cfg.defaultId);
    } else if (nodes.length && items[nodes[0].dataset.node]) {
      render(nodes[0].dataset.node);
    }

    return { select: render };
  }

  /* 7. 双方向 data-ref スポットライト＆ジャンプ＋元位置復帰 */
  function initBidirectionalRefs() {
    const allRefs = Array.from(document.querySelectorAll("[data-ref]"));
    if (allRefs.length === 0) return;

    let returnBtn = document.querySelector(".return-origin-btn");
    if (!returnBtn) {
      returnBtn = document.createElement("button");
      returnBtn.type = "button";
      returnBtn.className = "return-origin-btn";
      returnBtn.textContent = "元の位置へ戻る";
      document.body.appendChild(returnBtn);
    }

    let lastOriginY = null;
    returnBtn.addEventListener("click", function () {
      if (lastOriginY !== null) {
        window.scrollTo({ top: lastOriginY, behavior: "smooth" });
        lastOriginY = null;
        returnBtn.classList.remove("is-visible");
      }
    });

    function setSpotlight(refId, groupEl, active) {
      const scope = groupEl || document;
      const peers = Array.from(scope.querySelectorAll("[data-ref]"));
      peers.forEach(function (el) {
        if (!active) {
          el.classList.remove("is-spotlight-dim", "is-spotlight-hit");
        } else if (el.dataset.ref === refId) {
          el.classList.remove("is-spotlight-dim");
          el.classList.add("is-spotlight-hit");
        } else {
          el.classList.add("is-spotlight-dim");
          el.classList.remove("is-spotlight-hit");
        }
      });
    }

    allRefs.forEach(function (el) {
      const refId = el.dataset.ref;
      const group = el.closest("[data-ref-group]");
      el.addEventListener("mouseenter", function () { setSpotlight(refId, group, true); });
      el.addEventListener("mouseleave", function () { setSpotlight(refId, group, false); });
      el.addEventListener("click", function () {
        const matches = Array.from(document.querySelectorAll('[data-ref="' + CSS.escape(refId) + '"]'));
        const target = matches.find(function (m) { return m !== el; });
        if (!target) return;
        const rect = target.getBoundingClientRect();
        const offscreen = rect.top < 70 || rect.bottom > window.innerHeight - 40;
        if (offscreen) {
          lastOriginY = window.scrollY;
          returnBtn.classList.add("is-visible");
          target.scrollIntoView({ behavior: "smooth", block: "center" });
        }
        target.classList.remove("is-jump-pulse");
        void target.offsetWidth;
        target.classList.add("is-jump-pulse");
      });
    });
  }

  document.addEventListener("DOMContentLoaded", function () {
    initNav();
    initToc();
    initCodeChipWrapping();
    initFootnoteTooltips();
    initCopyButtons();
    initBidirectionalRefs();
  });

  window.CarbDocs = {
    escHtml: escHtml,
    formatBreakableCodeHtml: formatBreakableCodeHtml,
    copyText: copyText,
    initInspector: initInspector,
    initCopyButtons: initCopyButtons,
    initCodeChipWrapping: initCodeChipWrapping
  };
})();
