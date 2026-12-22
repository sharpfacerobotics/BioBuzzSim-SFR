package biobuzz;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/** Just enough JSON for the bridge's one-line messages. Android's org.json is a stub in JVM tests. */
final class Json {
    private final String text;
    private int at;

    private Json(String text) { this.text = text; }

    static Object parse(String text) {
        Json p = new Json(text);
        Object value = p.value();
        p.space();
        if (p.at != text.length()) throw p.error("trailing characters");
        return value;
    }

    @SuppressWarnings("unchecked")
    static Map<String, Object> object(Object o) {
        if (o instanceof Map) return (Map<String, Object>) o;
        throw new IllegalStateException("Expected a JSON object, got " + o);
    }

    @SuppressWarnings("unchecked")
    static List<Object> list(Object o) {
        if (o == null) return new ArrayList<>();
        if (o instanceof List) return (List<Object>) o;
        throw new IllegalStateException("Expected a JSON array, got " + o);
    }

    static double number(Map<String, Object> m, String key, double fallback) {
        Object o = m.get(key);
        return o instanceof Number ? ((Number) o).doubleValue() : fallback;
    }

    // Non-finite values would break the helper's JSON.parse. Zero is the safe command.
    static String num(double v) {
        return Double.isFinite(v) ? String.format(Locale.ROOT, "%.9g", v) : "0";
    }

    static String quote(String s) {
        StringBuilder b = new StringBuilder("\"");
        for (char c : s.toCharArray()) {
            if (c == '"' || c == '\\') b.append('\\').append(c);
            else if (c < 0x20) b.append(String.format(Locale.ROOT, "\\u%04x", (int) c));
            else b.append(c);
        }
        return b.append('"').toString();
    }

    private IllegalStateException error(String why) {
        return new IllegalStateException("Bad JSON from physics helper (" + why + " at " + at + "): " + text);
    }

    private void space() {
        while (at < text.length() && Character.isWhitespace(text.charAt(at))) at++;
    }

    private boolean eat(char c) {
        space();
        if (at < text.length() && text.charAt(at) == c) {
            at++;
            return true;
        }
        return false;
    }

    private Object value() {
        space();
        if (at >= text.length()) throw error("unexpected end");
        char c = text.charAt(at);
        if (c == '{') {
            at++;
            Map<String, Object> m = new LinkedHashMap<>();
            if (eat('}')) return m;
            do {
                space();
                String key = string();
                if (!eat(':')) throw error("expected ':'");
                m.put(key, value());
            } while (eat(','));
            if (!eat('}')) throw error("expected '}'");
            return m;
        }
        if (c == '[') {
            at++;
            List<Object> l = new ArrayList<>();
            if (eat(']')) return l;
            do l.add(value()); while (eat(','));
            if (!eat(']')) throw error("expected ']'");
            return l;
        }
        if (c == '"') return string();
        if (text.startsWith("true", at)) { at += 4; return Boolean.TRUE; }
        if (text.startsWith("false", at)) { at += 5; return Boolean.FALSE; }
        if (text.startsWith("null", at)) { at += 4; return null; }
        int start = at;
        while (at < text.length() && "+-0123456789.eE".indexOf(text.charAt(at)) >= 0) at++;
        if (start == at) throw error("unexpected '" + c + "'");
        return Double.parseDouble(text.substring(start, at));
    }

    private String string() {
        if (at >= text.length() || text.charAt(at) != '"') throw error("expected a string");
        StringBuilder b = new StringBuilder();
        for (at++; at < text.length(); at++) {
            char c = text.charAt(at);
            if (c == '"') { at++; return b.toString(); }
            if (c != '\\') { b.append(c); continue; }
            char e = text.charAt(++at);
            switch (e) {
                case 'n': b.append('\n'); break;
                case 't': b.append('\t'); break;
                case 'r': b.append('\r'); break;
                case 'b': b.append('\b'); break;
                case 'f': b.append('\f'); break;
                case 'u': b.append((char) Integer.parseInt(text.substring(at + 1, at + 5), 16)); at += 4; break;
                default: b.append(e);
            }
        }
        throw error("unterminated string");
    }
}
