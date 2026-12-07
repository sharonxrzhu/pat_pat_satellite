// Highlight the section in the desktop navigation as the reader scrolls.
(() => {
  const headings = [...document.querySelectorAll('main section')];
  const links = [...document.querySelectorAll('aside nav a')];
  function highlight() {
    let current = headings[0];
    for (const section of headings) {
      if (section.getBoundingClientRect().top <= 150) current = section;
    }
    links.forEach(link => {
      const active = link.hash === '#' + current.id;
      link.classList.toggle('active', active);
      if (active) link.setAttribute('aria-current', 'location');
      else link.removeAttribute('aria-current');
    });
  }
  window.addEventListener('scroll', highlight, {passive: true});
  highlight();
  document.querySelectorAll('.mobile-index a').forEach(link => link.addEventListener('click', () => {
    link.closest('details').open = false;
  }));
})();
