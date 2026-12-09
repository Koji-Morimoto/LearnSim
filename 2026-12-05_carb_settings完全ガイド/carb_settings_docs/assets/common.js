/* ==========================================================================
   Isaac Sim 6.2.0 carb.settings 完全ガイド 共通 JS（オフライン完結）
   - 統一スティッキーナビ描画＆アクティブ表示
   - ページ内目次（ScrollSpy）自動構築
   - コードブロック「コピー」ボタン（1.5秒「コピー済み」表示）
   - SVG クリック連動インスペクタ共通エンジン
   - 双方向 data-ref ホバースポットライト＆クリック移動＋元位置復帰ボタン
   ========================================================================== */
(function () {
  "use strict";

  const NAV_PAGES = [
    { id: "index", href: "index.html", label: "トップ", badge: "" },
    { id: "01", href: "01_architecture.html", label: "01 構造・優先順位", badge: "解説" },
    { id: "02", href: "02_runtime_lifecycle.html", label: "02 反映5類型・UI", badge: "解説" },
    { id: "03", href: "03_performance_sync.html", label: "03 性能・二層同期", badge: "解説" },
    { id: "04", href: "04_handson_howto.html", label: "04 演習・レシピ", badge: "演習" },
    { id: "05", href: "05_cheatsheet.html", label: "05 チートシート", badge: "索引" },
    { id: "06", href: "06_dump_viewer.html", label: "06 ダンプビューア", badge: "ツール" }
  ];

  function escHtml(str) {
    return String(str == null ? "" : str)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;")
      .replace(/'/g, "&#39;");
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

  /* 2. ページ内目次（ScrollSpy） */
  function initToc() {
    const toc = document.getElementById("page-toc");
    const main = document.querySelector("main.page-main");
    if (!toc || !main) return;
    const headings = Array.from(main.querySelectorAll("h2[id], h3[id]"));
    if (headings.length === 0) return;

    const listHtml = headings.map(function (h) {
      const isSub = h.tagName === "H3";
      // バッジ文字列を除いた純テキスト（なければ全体）
      const clone = h.cloneNode(true);
      clone.querySelectorAll(".badge, .status-badge, .ref-badge").forEach(function (b) { b.remove(); });
      const text = (clone.textContent || h.textContent || "").trim();
      return '<li><a href="#' + escHtml(h.id) + '" class="' + (isSub ? "is-sub" : "") + '" data-toc-id="' + escHtml(h.id) + '">' + escHtml(text) + "</a></li>";
    }).join("");

    toc.innerHTML = '<div class="page-toc-title">このページの目次</div><ul class="toc-list">' + listHtml + "</ul>";

    const links = Array.from(toc.querySelectorAll("a[data-toc-id]"));
    function updateActive() {
      const offset = 110;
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

  /* 3. コードブロック自動コピーボタン */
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

  /* 4. クリック連動インスペクタ共通エンジン */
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

      const metaCards = [];
      if (item.keys && item.keys.length) {
        const keyChips = item.keys.map(function (k) { return '<span class="code-chip">' + escHtml(k) + "</span>"; }).join(" ");
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">関連 carb.settings キー</span>' + keyChips + "</div>");
      }
      if (item.source) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">ソースコード根拠</span>' + escHtml(item.source) + "</div>");
      }
      if (item.measurement) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">実測結果・挙動</span>' + escHtml(item.measurement) + "</div>");
      }
      if (item.pitfall) {
        metaCards.push('<div class="inspector-meta-item"><span class="inspector-meta-label">ハマりどころ・注意点</span>' + escHtml(item.pitfall) + "</div>");
      }

      panel.innerHTML =
        '<div class="inspector-head">' +
          badgeHtml +
          '<h4 class="inspector-title">' + escHtml(item.title) + "</h4>" +
          statusHtml +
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

  /* 5. 双方向 data-ref スポットライト＆ジャンプ＋元位置復帰 */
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
    initCopyButtons();
    initBidirectionalRefs();
  });

  window.CarbDocs = {
    escHtml: escHtml,
    copyText: copyText,
    initInspector: initInspector,
    initCopyButtons: initCopyButtons
  };
})();
