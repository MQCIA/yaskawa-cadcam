const BASE = process.env.NEXT_PUBLIC_API_URL ?? "http://localhost:8000";

export async function analyzeCad(file: File) {
  const form = new FormData();
  form.append("file", file);
  const res = await fetch(`${BASE}/api/analyze-cad`, {
    method: "POST",
    body: form,
  });
  if (!res.ok) throw new Error(`CAD analysis failed: ${res.status}`);
  return res.json();
}
