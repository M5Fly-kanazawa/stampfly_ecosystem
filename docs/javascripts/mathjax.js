// MathJax configuration for Material for MkDocs (pymdownx.arithmatex, generic mode).
// Material for MkDocs 用の MathJax 設定（pymdownx.arithmatex の generic モード）。
// Loaded BEFORE the MathJax script itself (see extra_javascript in .mkdocs/mkdocs.yml).
// MathJax 本体より先に読み込む（.mkdocs/mkdocs.yml の extra_javascript を参照）。
window.MathJax = {
  tex: {
    inlineMath: [["\\(", "\\)"]],
    displayMath: [["\\[", "\\]"]],
    processEscapes: true,
    processEnvironments: true
  },
  options: {
    ignoreHtmlClass: ".*|",
    processHtmlClass: "arithmatex"
  }
};

// Re-typeset after every page change when instant navigation is enabled.
// instant navigation（ページ遷移の高速化）有効時も、遷移のたびに数式を再描画する。
document$.subscribe(() => {
  MathJax.startup.output.clearCache();
  MathJax.typesetClear();
  MathJax.texReset();
  MathJax.typesetPromise();
});
