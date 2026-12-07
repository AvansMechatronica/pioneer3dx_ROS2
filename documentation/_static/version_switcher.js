// Versiekeuze voor de documentatie op GitHub Pages.
// Elke branch (2026, 2027, ...) staat in een eigen map op gh-pages;
// de lijst met versies staat in <site>/versions.json.
(function () {
  function init() {
    var meta = document.querySelector('meta[name="docs-version"]');
    if (!meta) return;
    var current = meta.getAttribute('content');
    var path = window.location.pathname;
    var marker = '/' + current + '/';
    var idx = path.indexOf(marker);
    if (idx < 0) return; // lokaal gebouwd of niet in een versiemap
    var siteRoot = path.substring(0, idx + 1);
    var rest = path.substring(idx + marker.length);

    fetch(siteRoot + 'versions.json', { cache: 'no-cache' })
      .then(function (r) { return r.json(); })
      .then(function (versions) {
        if (versions.indexOf(current) < 0) versions.push(current);
        var box = document.createElement('div');
        box.className = 'version-switcher';
        var select = document.createElement('select');
        select.setAttribute('aria-label', 'Versie');
        versions.forEach(function (v) {
          var opt = document.createElement('option');
          opt.value = v;
          opt.textContent = 'Versie ' + v;
          if (v === current) opt.selected = true;
          select.appendChild(opt);
        });
        select.addEventListener('change', function () {
          var target = siteRoot + select.value + '/';
          var page = target + rest;
          // Probeer dezelfde pagina in de andere versie, anders de startpagina.
          fetch(page, { method: 'HEAD' })
            .then(function (r) { window.location.href = r.ok ? page : target; })
            .catch(function () { window.location.href = target; });
        });
        box.appendChild(select);
        var anchor = document.querySelector('.wy-side-nav-search') || document.body;
        anchor.appendChild(box);
      })
      .catch(function () { /* geen versions.json: geen keuzelijst */ });
  }
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();
