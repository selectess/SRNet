/* SRNet site — hero film: muted ambient loop + explicit "with sound" launch */
document.addEventListener('DOMContentLoaded', function () {
  document.querySelectorAll('.film').forEach(function (film) {
    var video = film.querySelector('video');
    var btn = film.querySelector('.film-play');
    if (!video || !btn) return;
    btn.addEventListener('click', function () {
      video.muted = false;
      video.controls = true;
      video.loop = false;
      btn.style.display = 'none';
      video.play();
    });
  });
});
