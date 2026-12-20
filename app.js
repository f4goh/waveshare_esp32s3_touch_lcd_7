document.addEventListener("DOMContentLoaded", () => {
  const statusEl = document.getElementById("browser-status");
  if (window.location.protocol === "file:") {
    statusEl.innerHTML =
      "<strong>Erreur <code>file://</code> :</strong> Chrome bloque le téléchargement du <code>manifest.json</code> en fichier local.<br>" +
      "Lancez un serveur local dans le dossier <code>web_flasher</code> :<br>" +
      "<code>python3 -m http.server 8080</code> puis ouvrez <strong>http://localhost:8080</strong> (ou lancez <code>./start_flasher.sh</code>).";
    statusEl.style.color = "#ffb224";
    return;
  }

  if (!("serial" in navigator)) {
    statusEl.textContent =
      "Attention : Web Serial n'est pas détecté dans ce navigateur. Ouvrez cette page avec Chrome ou Edge (via http://localhost ou HTTPS).";
    statusEl.style.color = "#ff6b5e";
  } else {
    statusEl.textContent =
      "Web Serial prêt. Branchez la carte Waveshare ESP32-S3-Touch-LCD-7 puis cliquez sur Installer.";
    statusEl.style.color = "#46d483";
  }
});
