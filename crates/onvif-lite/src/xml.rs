//! Bounded, zero-dependency XML scanner and escaper for ONVIF SOAP 1.1 & 1.2 messages.

/// Maximum accepted SOAP HTTP request body size (64 KiB) to guard embedded RAM.
pub const MAX_SOAP_BODY_BYTES: usize = 64 * 1024;

/// SOAP 1.2 Envelope namespace URI.
pub const NS_SOAP12: &str = "http://www.w3.org/2003/05/soap-envelope";

/// SOAP 1.1 Envelope namespace URI.
pub const NS_SOAP11: &str = "http://schemas.xmlsoap.org/soap/envelope/";

/// Detected SOAP protocol version for a request/response pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SoapVersion {
    Soap12,
    Soap11,
}

impl SoapVersion {
    #[inline]
    pub const fn envelope_ns(self) -> &'static str {
        match self {
            Self::Soap12 => NS_SOAP12,
            Self::Soap11 => NS_SOAP11,
        }
    }

    #[inline]
    pub const fn content_type(self) -> &'static str {
        match self {
            Self::Soap12 => "application/soap+xml; charset=utf-8",
            Self::Soap11 => "text/xml; charset=utf-8",
        }
    }
}

/// Escape text for safe inclusion in XML element content or double-quoted attributes.
pub fn xml_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c => out.push(c),
        }
    }
    out
}

/// Unescape standard XML entities (`&amp;`, `&lt;`, `&gt;`, `&quot;`, `&apos;`, `&#...;`).
pub fn xml_unescape(input: &str) -> String {
    if !input.contains('&') {
        return input.to_owned();
    }
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        if let Some(semi) = after.find(';') {
            let entity = &after[..semi];
            let decoded = match entity {
                "amp" => Some('&'),
                "lt" => Some('<'),
                "gt" => Some('>'),
                "quot" => Some('"'),
                "apos" => Some('\''),
                _ if entity.starts_with("#x") || entity.starts_with("#X") => {
                    u32::from_str_radix(&entity[2..], 16)
                        .ok()
                        .and_then(char::from_u32)
                }
                _ if entity.starts_with('#') => {
                    entity[1..].parse::<u32>().ok().and_then(char::from_u32)
                }
                _ => None,
            };
            if let Some(c) = decoded {
                out.push(c);
                rest = &after[semi + 1..];
                continue;
            }
        }
        out.push('&');
        rest = after;
    }
    out.push_str(rest);
    out
}

/// Detect SOAP 1.2 vs SOAP 1.1 from the envelope XML and HTTP `Content-Type` header.
pub fn detect_soap_version(xml: &str, content_type: Option<&str>) -> SoapVersion {
    if xml.contains(NS_SOAP11) && !xml.contains(NS_SOAP12) {
        return SoapVersion::Soap11;
    }
    if xml.contains(NS_SOAP12) {
        return SoapVersion::Soap12;
    }
    if let Some(ct) = content_type {
        let lower = ct.to_ascii_lowercase();
        if lower.contains("text/xml") && !lower.contains("soap+xml") {
            return SoapVersion::Soap11;
        }
    }
    SoapVersion::Soap12
}

/// Strip XML comments (`<!-- ... -->`) and processing instructions (`<? ... ?>`) so
/// downstream tag scanners cannot be confused by commented-out tags.
pub fn strip_comments_and_pis(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while !rest.is_empty() {
        let next_comment = rest.find("<!--");
        let next_pi = rest.find("<?");
        match (next_comment, next_pi) {
            (Some(c), Some(p)) if c < p => {
                out.push_str(&rest[..c]);
                let after = &rest[c + 4..];
                if let Some(end) = after.find("-->") {
                    rest = &after[end + 3..];
                } else {
                    break;
                }
            }
            (_, Some(p)) => {
                out.push_str(&rest[..p]);
                let after = &rest[p + 2..];
                if let Some(end) = after.find("?>") {
                    rest = &after[end + 2..];
                } else {
                    break;
                }
            }
            (Some(c), None) => {
                out.push_str(&rest[..c]);
                let after = &rest[c + 4..];
                if let Some(end) = after.find("-->") {
                    rest = &after[end + 3..];
                } else {
                    break;
                }
            }
            (None, None) => {
                out.push_str(rest);
                break;
            }
        }
    }
    out
}

/// Strip namespace prefix (`ns:Local` -> `Local`).
#[inline]
pub fn local_name(qname: &str) -> &str {
    match qname.rsplit_once(':') {
        Some((_, local)) => local,
        None => qname,
    }
}

/// Find the first element matching `target_local` (ignoring namespace prefix), returning
/// `(attributes_slice, inner_xml_slice)`. Self-closing elements return `(attrs, "")`.
pub fn find_element_with_attrs<'a>(xml: &'a str, target_local: &str) -> Option<(&'a str, &'a str)> {
    let bytes = xml.as_bytes();
    let mut pos = 0usize;

    while pos < bytes.len() {
        let rel_lt = xml[pos..].find('<')?;
        let start = pos + rel_lt;
        let after_lt = start + 1;
        if after_lt >= bytes.len() {
            return None;
        }
        let next_b = bytes[after_lt];
        // Skip closing tags `</...`, declarations `<!...`, or PIs `<?...`
        if next_b == b'/' || next_b == b'!' || next_b == b'?' {
            pos = find_tag_end(xml, start + 1).map_or(bytes.len(), |e| e + 1);
            continue;
        }

        let tag_end = find_tag_end(xml, after_lt)?;
        let tag_inside = xml[after_lt..tag_end].trim();
        let self_closing = tag_inside.ends_with('/');
        let tag_core = if self_closing {
            tag_inside[..tag_inside.len() - 1].trim_end()
        } else {
            tag_inside
        };

        let (qname, attrs) = split_qname_attrs(tag_core);
        if local_name(qname) == target_local {
            if self_closing {
                return Some((attrs, ""));
            }
            let content_start = tag_end + 1;
            let content_end = find_matching_close(xml, content_start, target_local)?;
            return Some((attrs, &xml[content_start..content_end]));
        }

        pos = tag_end + 1;
    }
    None
}

/// Convenience wrapper returning only the inner XML of the first matching element.
#[inline]
pub fn find_element_inner<'a>(xml: &'a str, target_local: &str) -> Option<&'a str> {
    find_element_with_attrs(xml, target_local).map(|(_, inner)| inner)
}

/// Find the local name and inner XML of the first child element inside `xml` (e.g. the
/// SOAP action element inside `<s:Body>`).
pub fn first_child_element(xml: &str) -> Option<(&str, &str, &str)> {
    let bytes = xml.as_bytes();
    let mut pos = 0usize;
    while pos < bytes.len() {
        let rel_lt = xml[pos..].find('<')?;
        let start = pos + rel_lt;
        let after_lt = start + 1;
        if after_lt >= bytes.len() {
            return None;
        }
        let next_b = bytes[after_lt];
        if next_b == b'/' || next_b == b'!' || next_b == b'?' {
            pos = find_tag_end(xml, after_lt).map_or(bytes.len(), |e| e + 1);
            continue;
        }
        let tag_end = find_tag_end(xml, after_lt)?;
        let tag_inside = xml[after_lt..tag_end].trim();
        let self_closing = tag_inside.ends_with('/');
        let tag_core = if self_closing {
            tag_inside[..tag_inside.len() - 1].trim_end()
        } else {
            tag_inside
        };
        let (qname, attrs) = split_qname_attrs(tag_core);
        let lname = local_name(qname);
        if self_closing {
            return Some((lname, attrs, ""));
        }
        let content_start = tag_end + 1;
        let content_end = find_matching_close(xml, content_start, lname)?;
        return Some((lname, attrs, &xml[content_start..content_end]));
    }
    None
}

/// Extract an XML attribute value (by local name) from an element's attributes slice.
pub fn extract_attr<'a>(attrs: &'a str, target_attr: &str) -> Option<&'a str> {
    let bytes = attrs.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let name_start = i;
        while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'=' {
            i += 1;
        }
        let name = &attrs[name_start..i];
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            break;
        }
        i += 1; // skip '='
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let quote = bytes[i];
        if quote != b'"' && quote != b'\'' {
            break;
        }
        i += 1;
        let val_start = i;
        while i < bytes.len() && bytes[i] != quote {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let val = &attrs[val_start..i];
        i += 1; // skip closing quote
        if local_name(name) == target_attr {
            return Some(val);
        }
    }
    None
}

fn find_tag_end(xml: &str, start: usize) -> Option<usize> {
    let bytes = xml.as_bytes();
    let mut quote: Option<u8> = None;
    let mut i = start;
    while i < bytes.len() {
        let b = bytes[i];
        match quote {
            Some(q) => {
                if b == q {
                    quote = None;
                }
            }
            None => {
                if b == b'"' || b == b'\'' {
                    quote = Some(b);
                } else if b == b'>' {
                    return Some(i);
                }
            }
        }
        i += 1;
    }
    None
}

fn split_qname_attrs(tag_core: &str) -> (&str, &str) {
    match tag_core.find(|c: char| c.is_ascii_whitespace()) {
        Some(idx) => (&tag_core[..idx], tag_core[idx..].trim()),
        None => (tag_core, ""),
    }
}

fn find_matching_close(xml: &str, start: usize, target_local: &str) -> Option<usize> {
    let bytes = xml.as_bytes();
    let mut depth = 1usize;
    let mut pos = start;

    while pos < bytes.len() {
        let rel_lt = xml[pos..].find('<')?;
        let lt = pos + rel_lt;
        let after_lt = lt + 1;
        if after_lt >= bytes.len() {
            return None;
        }
        let tag_end = find_tag_end(xml, after_lt)?;
        if bytes[after_lt] == b'/' {
            let close_name = xml[after_lt + 1..tag_end].trim();
            if local_name(close_name) == target_local {
                depth -= 1;
                if depth == 0 {
                    return Some(lt);
                }
            }
        } else if bytes[after_lt] != b'!' && bytes[after_lt] != b'?' {
            let inside = xml[after_lt..tag_end].trim();
            if !inside.ends_with('/') {
                let (qname, _) = split_qname_attrs(inside);
                if local_name(qname) == target_local {
                    depth += 1;
                }
            }
        }
        pos = tag_end + 1;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_soap12_and_soap11_body_and_attributes() {
        let doc = r#"<?xml version="1.0"?>
        <!-- <s:Body><Fake/></s:Body> -->
        <s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope" xmlns:tptz="http://www.onvif.org/ver20/ptz/wsdl" xmlns:tt="http://www.onvif.org/ver10/schema">
          <s:Body>
            <tptz:ContinuousMove>
              <tptz:ProfileToken>profile_main</tptz:ProfileToken>
              <tptz:Velocity>
                <tt:PanTilt x="0.5" y="-0.25"/>
                <tt:Zoom x="0.1"/>
              </tptz:Velocity>
            </tptz:ContinuousMove>
          </s:Body>
        </s:Envelope>"#;

        let clean = strip_comments_and_pis(doc);
        assert_eq!(detect_soap_version(&clean, None), SoapVersion::Soap12);
        let body = find_element_inner(&clean, "Body").unwrap();
        let (action, _, action_inner) = first_child_element(body).unwrap();
        assert_eq!(action, "ContinuousMove");
        assert_eq!(
            find_element_inner(action_inner, "ProfileToken")
                .unwrap()
                .trim(),
            "profile_main"
        );
        let (pt_attrs, _) = find_element_with_attrs(action_inner, "PanTilt").unwrap();
        assert_eq!(extract_attr(pt_attrs, "x"), Some("0.5"));
        assert_eq!(extract_attr(pt_attrs, "y"), Some("-0.25"));
    }

    #[test]
    fn escapes_and_unescapes_xml_entities() {
        let raw = r#"A & B < C > D "E" 'F'"#;
        let esc = xml_escape(raw);
        assert_eq!(esc, "A &amp; B &lt; C &gt; D &quot;E&quot; &apos;F&apos;");
        assert_eq!(xml_unescape(&esc), raw);
        assert_eq!(xml_unescape("&#65;&#x42;"), "AB");
    }
}
