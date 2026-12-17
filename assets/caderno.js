/* Caderno em seções que abrem e fecham: links internos abrem a seção certa,
   botões "abrir/fechar tudo" e aviso de redimensionamento ao abrir (gráficos e cenas 3D). */
(function () {
  function abrirAte(el) {
    for (let n = el; n; n = n.parentElement) if (n.tagName === "DETAILS") n.open = true;
  }
  function irPara(id, empilhar) {
    if (!id) return false;
    const el = document.getElementById(id);
    if (!el) return false;
    abrirAte(el);
    requestAnimationFrame(() => el.scrollIntoView({ behavior: "smooth", block: "start" }));
    if (empilhar) history.pushState(null, "", "#" + id);
    return true;
  }
  document.addEventListener("click", e => {
    const a = e.target.closest('a[href^="#"]');
    if (!a) return;
    const id = decodeURIComponent(a.getAttribute("href").slice(1));
    if (irPara(id, true)) e.preventDefault();
  });
  window.addEventListener("hashchange", () => irPara(decodeURIComponent(location.hash.slice(1)), false));
  if (location.hash) irPara(decodeURIComponent(location.hash.slice(1)), false);

  for (const b of document.querySelectorAll("[data-acao]")) {
    b.addEventListener("click", () => {
      const abrir = b.dataset.acao === "abrir";
      for (const d of document.querySelectorAll("details.sec, details.sub")) d.open = abrir;
    });
  }
  // o evento "toggle" não sobe, mas passa pela captura
  document.addEventListener("toggle", e => {
    if (e.target.open) requestAnimationFrame(() => window.dispatchEvent(new Event("resize")));
  }, true);
})();
